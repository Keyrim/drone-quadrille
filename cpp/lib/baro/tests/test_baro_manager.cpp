#include "capture_log_sink.hpp"
#include "fake_baro_backend.hpp"
#include "recording_baro_listener.hpp"

#include "baro/constants/baro_timings.hpp"
#include "baro/models/baro_data.hpp"
#include "baro/models/baro_measures.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/types/baro_event.hpp"
#include "baro/types/baro_state.hpp"
#include "baro/types/step_result.hpp"
#include "diag/services/diag_manager.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_foundation/pointer_callback.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>

namespace quadrille::baro
{
namespace
{

    using std::chrono::milliseconds;

    /** @brief An action that a timer manager runs once, at one of its hooks */
    using Action = act::foundation::PointerCallback<>;

    constexpr int RETRIES = 10;
    constexpr int FLAKY_READS = 3;

    /** @brief The measures the backend gives */
    constexpr BaroMeasures MEASURES{.pressure = 101325.0F, .temperature = 21.5F};

    /** @brief Check a measure against the one expected */
    void expectValue(const std::optional<float> &actual, const std::optional<float> &expected)
    {
        ASSERT_EQ(actual.has_value(), expected.has_value());
        if (actual.has_value() && expected.has_value())
        {
            EXPECT_FLOAT_EQ(*actual, *expected);
        }
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class BaroManagerTest : public ::testing::Test
    {
      protected:
        /** @param capacity The events the object holds */
        explicit BaroManagerTest(std::size_t capacity = BaroManager::QUEUE_CAPACITY)
            : m_events(capacity)
        {
        }

        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            // The program starts the object, once init() succeeded; here, nothing runs before
            // pump().
            m_events.start(m_manager);
        }

        /** @brief Handle the events posted so far, and those they post, in this thread */
        void pump()
        {
            m_events.runUntilIdle();
        }

        /** @brief Count the lines of the log that hold every text given */
        [[nodiscard]] std::size_t linesWith(std::initializer_list<std::string_view> texts) const
        {
            std::size_t count = 0;
            for (const std::string &line : m_sink.lines)
            {
                bool all = true;
                for (const std::string_view text : texts)
                {
                    all = all && line.find(text) != std::string::npos;
                }
                count += all ? 1 : 0;
            }
            return count;
        }

        /** @brief End the probe, then the configuration, both OK */
        void configured()
        {
            m_backend.finish(StepResult::OK);
            pump();
            m_backend.finish(StepResult::OK);
            pump();
        }

        /** @brief A read due, then the end of its read */
        void sample(StepResult result)
        {
            m_logical.advance(READ_PERIOD);
            pump();
            m_backend.finish(result);
            pump();
        }

        /** @brief Start the manager, probe and configure the barometer, then its first sample,
         *         read OK: MEASURING */
        void measuring()
        {
            ASSERT_TRUE(m_manager.init());
            pump();
            configured();
            sample(StepResult::OK);
            ASSERT_FALSE(m_listener.data.empty());
            ASSERT_EQ(m_listener.data.back().state, BaroState::MEASURING);
        }

        /** @brief Start the manager, and lose the barometer: its probe does not answer */
        void lost()
        {
            ASSERT_TRUE(m_manager.init());
            pump();
            m_backend.finish(StepResult::NO_ANSWER);
            pump();
            ASSERT_FALSE(m_listener.data.empty());
            ASSERT_EQ(m_listener.data.back().state, BaroState::LOST);
        }

        /** @brief From MEASURING, lose the barometer by its failed reads, then probe and
         *         configure it again, and read its first sample: MEASURING again */
        void lostAndBack()
        {
            for (std::uint32_t i = 0; i < READ_FAILURES; ++i)
            {
                sample(StepResult::NO_ANSWER);
            }
            ASSERT_EQ(m_listener.data.back().state, BaroState::LOST);
            m_system.advance(RETRY_DELAY);
            pump();
            configured();
            sample(StepResult::OK);
            ASSERT_EQ(m_listener.data.back().state, BaroState::MEASURING);
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_sink};
        act::ao::ManualActiveObject<BaroEvent> m_events;
        FakeBaroBackend m_backend;
        RecordingBaroListener m_listener;
        BaroManager m_manager{
            {.system = m_system, .logical = m_logical}, m_diag, m_events, m_backend, m_listener};
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class BaroManagerSmallQueueTest : public BaroManagerTest
    {
      protected:
        /** @brief The object of baro holds one event: the one handled, or one waiting */
        BaroManagerSmallQueueTest()
            : BaroManagerTest(1)
        {
        }
    };

    TEST_F(BaroManagerTest, InitPostsTheStartThenProbes)
    {
        EXPECT_TRUE(m_manager.init());
        EXPECT_EQ(m_backend.starts, 1U);
        // The machine starts in the handler, not in init().
        EXPECT_EQ(m_events.pending(), 1U);
        EXPECT_EQ(m_backend.probes, 0U);

        pump();

        EXPECT_EQ(m_backend.probes, 1U);
        ASSERT_EQ(m_listener.data.size(), 1U);
        EXPECT_EQ(m_listener.data[0].state, BaroState::STARTING);
    }

    TEST_F(BaroManagerTest, ReachesMeasuringAndGivesSamples)
    {
        m_backend.measuresValue = MEASURES;
        ASSERT_TRUE(m_manager.init());
        pump();
        configured();
        // Configured: MEASURING is told at the first read that ends OK, not before.
        EXPECT_EQ(m_backend.configures, 1U);
        EXPECT_EQ(m_listener.data.back().state, BaroState::STARTING);

        m_logical.advance(READ_PERIOD);
        // The time of the sample is read when the handler takes the read due.
        m_logical.advance(milliseconds{1});
        pump();
        EXPECT_EQ(m_backend.reads, 1U);

        // A read due while the read runs: no second read, the sample missed.
        m_logical.advance(READ_PERIOD);
        pump();
        EXPECT_EQ(m_backend.reads, 1U);
        EXPECT_EQ(m_manager.missedSamples(), 1U);

        m_backend.finish(StepResult::OK);
        pump();

        // STARTING, then MEASURING with no values, then the sample.
        ASSERT_EQ(m_listener.data.size(), 3U);
        EXPECT_EQ(m_listener.data[1].state, BaroState::MEASURING);
        EXPECT_FALSE(m_listener.data[1].measures.pressure.has_value());
        EXPECT_FALSE(m_listener.data[1].measures.temperature.has_value());
        const BaroData &data = m_listener.data[2];
        EXPECT_EQ(data.state, BaroState::MEASURING);
        EXPECT_EQ(data.time, act::os::Clock::time_point{READ_PERIOD + milliseconds{1}});
        expectValue(data.measures.pressure, MEASURES.pressure);
        expectValue(data.measures.temperature, MEASURES.temperature);

        // The next beat reads again.
        m_logical.advance(READ_PERIOD);
        pump();
        EXPECT_EQ(m_backend.reads, 2U);
    }

    TEST_F(BaroManagerTest, TheReadsAreOnTheLogicalClock)
    {
        measuring();
        const std::size_t reads = m_backend.reads;

        m_system.advance(std::chrono::seconds{1});
        pump();

        EXPECT_EQ(m_backend.reads, reads);
        EXPECT_EQ(m_listener.data.back().state, BaroState::MEASURING);

        m_logical.advance(READ_PERIOD);
        pump();
        EXPECT_EQ(m_backend.reads, reads + 1);
    }

    TEST_F(BaroManagerTest, AFailedReadGivesNoValues)
    {
        m_backend.measuresValue = MEASURES;
        measuring();
        const std::size_t before = m_listener.data.size();

        sample(StepResult::NO_ANSWER);

        ASSERT_EQ(m_listener.data.size(), before + 1);
        const BaroData &data = m_listener.data.back();
        EXPECT_EQ(data.state, BaroState::MEASURING);
        EXPECT_FALSE(data.measures.pressure.has_value());
        EXPECT_FALSE(data.measures.temperature.has_value());
    }

    TEST_F(BaroManagerTest, AStepPastItsDeadlineIsAborted)
    {
        ASSERT_TRUE(m_manager.init());
        pump();

        m_system.advance(STEP_DEADLINE - milliseconds{1});
        pump();
        EXPECT_EQ(m_backend.aborts, 0U);

        m_system.advance(milliseconds{1});
        pump();

        EXPECT_EQ(m_backend.aborts, 1U);
        EXPECT_EQ(m_listener.data.back().state, BaroState::LOST);
        EXPECT_EQ(linesWith({"WARN", "lost", "deadline passed"}), 1U);
    }

    TEST_F(BaroManagerTest, AConfigurePastItsDeadlineIsAborted)
    {
        ASSERT_TRUE(m_manager.init());
        pump();
        m_backend.finish(StepResult::OK);
        pump();
        ASSERT_EQ(m_backend.configures, 1U);

        m_system.advance(STEP_DEADLINE - milliseconds{1});
        pump();
        EXPECT_EQ(m_backend.aborts, 0U);

        m_system.advance(milliseconds{1});
        pump();

        EXPECT_EQ(m_backend.aborts, 1U);
        EXPECT_EQ(m_listener.data.back().state, BaroState::LOST);
        EXPECT_EQ(linesWith({"WARN", "lost", "configure failed", "deadline passed"}), 1U);
    }

    TEST_F(BaroManagerTest, StepDoneBeforeTheDeadlineWins)
    {
        ASSERT_TRUE(m_manager.init());
        pump();

        // Both are posted before the handler runs: the end was first.
        m_backend.finish(StepResult::OK);
        m_system.advance(STEP_DEADLINE);
        pump();

        EXPECT_EQ(m_backend.aborts, 0U);
        EXPECT_EQ(m_backend.configures, 1U);
        EXPECT_EQ(m_listener.data.back().state, BaroState::STARTING);
    }

    TEST_F(BaroManagerTest, AnEndDuringAbortIsDropped)
    {
        // The probe past its deadline ends during its abort: LOST all the same.
        ASSERT_TRUE(m_manager.init());
        pump();
        m_backend.finishDuringAbort = true;
        m_system.advance(STEP_DEADLINE);
        pump();
        EXPECT_EQ(m_backend.aborts, 1U);
        EXPECT_EQ(m_listener.data.back().state, BaroState::LOST);
        pump();
        EXPECT_EQ(m_backend.configures, 0U);

        // Back to MEASURING; a read past its deadline ends during its abort, while the next read
        // is already due: the next read starts, and the end of the read aborted is not its end.
        m_backend.finishDuringAbort = false;
        m_system.advance(RETRY_DELAY);
        pump();
        configured();
        m_backend.measuresValue = MEASURES;
        sample(StepResult::OK);
        ASSERT_EQ(m_listener.data.back().state, BaroState::MEASURING);
        m_logical.advance(READ_PERIOD);
        pump();
        ASSERT_EQ(m_backend.reads, 2U);
        const std::size_t before = m_listener.data.size();

        m_backend.finishDuringAbort = true;
        m_system.advance(STEP_DEADLINE);
        m_logical.advance(READ_PERIOD);
        pump();

        EXPECT_EQ(m_backend.aborts, 2U);
        EXPECT_EQ(m_backend.reads, 3U);
        // The read aborted gives a sample without values, and the next read has not ended.
        ASSERT_EQ(m_listener.data.size(), before + 1);
        EXPECT_FALSE(m_listener.data.back().measures.pressure.has_value());
    }

    TEST_F(BaroManagerTest, TheRetryIsOnTheSystemClock)
    {
        lost();

        m_logical.advance(RETRY_DELAY);
        pump();
        EXPECT_EQ(m_backend.probes, 1U);

        m_system.advance(RETRY_DELAY - milliseconds{1});
        pump();
        EXPECT_EQ(m_backend.probes, 1U);

        m_system.advance(milliseconds{1});
        pump();
        EXPECT_EQ(m_backend.probes, 2U);
    }

    TEST_F(BaroManagerTest, PlugBackRecovers)
    {
        lost();

        m_system.advance(RETRY_DELAY);
        pump();
        configured();
        // MEASURING is told at the first read that ends OK.
        EXPECT_EQ(m_listener.data.back().state, BaroState::LOST);
        sample(StepResult::OK);

        // STARTING, LOST, MEASURING, then the sample.
        ASSERT_EQ(m_listener.data.size(), 4U);
        EXPECT_EQ(m_listener.data[0].state, BaroState::STARTING);
        EXPECT_EQ(m_listener.data[1].state, BaroState::LOST);
        EXPECT_EQ(m_listener.data[2].state, BaroState::MEASURING);
        EXPECT_EQ(m_listener.data[3].state, BaroState::MEASURING);
        EXPECT_EQ(linesWith({"INFO", "back"}), 1U);
    }

    TEST_F(BaroManagerTest, RetriesDoNotFloodTheLog)
    {
        // Each probe fails at once: the barometer is LOST from the start.
        m_backend.immediate = StepResult::NO_ANSWER;
        ASSERT_TRUE(m_manager.init());
        pump();
        // The listener is told the start before the step that fails at once.
        ASSERT_EQ(m_listener.data.size(), 2U);
        EXPECT_EQ(m_listener.data[0].state, BaroState::STARTING);
        EXPECT_EQ(m_listener.data[1].state, BaroState::LOST);

        for (int i = 0; i < RETRIES; ++i)
        {
            m_system.advance(RETRY_DELAY);
            pump();
        }

        EXPECT_EQ(m_backend.probes, 1U + RETRIES);
        EXPECT_EQ(linesWith({"WARN"}), 1U);
        EXPECT_EQ(linesWith({"DEBUG"}), static_cast<std::size_t>(RETRIES));

        // The end of the run, with how many failed.
        m_backend.immediate = StepResult::OK;
        m_system.advance(RETRY_DELAY);
        pump();
        configured();
        sample(StepResult::OK);
        EXPECT_EQ(m_listener.data.back().state, BaroState::MEASURING);
        EXPECT_EQ(linesWith({"INFO", "back", "10"}), 1U);
    }

    TEST_F(BaroManagerTest, FailedReadsDoNotFloodTheLog)
    {
        measuring();

        for (int i = 0; i < FLAKY_READS; ++i)
        {
            sample(StepResult::NO_ANSWER);
            sample(StepResult::OK);
        }

        EXPECT_EQ(linesWith({"WARN", "read failed: no answer"}), 1U);
        EXPECT_EQ(linesWith({"DEBUG", "read"}), 0U);
        EXPECT_EQ(m_listener.data.back().state, BaroState::MEASURING);

        // Lost, then MEASURING again: the first failed read is logged again.
        lostAndBack();
        sample(StepResult::NO_ANSWER);

        EXPECT_EQ(linesWith({"WARN", "read failed: no answer"}), 2U);
        EXPECT_EQ(linesWith({"DEBUG", "read"}), 0U);
    }

    TEST_F(BaroManagerTest, AReadWithNoDataBeforeMeasuringIsNotLogged)
    {
        ASSERT_TRUE(m_manager.init());
        pump();
        configured();
        // The barometer has not measured yet: it has no data, which is not a failure to report.
        sample(StepResult::NO_DATA);
        sample(StepResult::OK);

        EXPECT_EQ(m_listener.data.back().state, BaroState::MEASURING);
        EXPECT_EQ(linesWith({"WARN"}), 0U);
    }

    TEST_F(BaroManagerTest, FailedReadsInARowLoseIt)
    {
        measuring();

        // The reads before the last fail for another reason than the last.
        for (std::uint32_t i = 0; i + 1 < READ_FAILURES; ++i)
        {
            sample(StepResult::NO_ANSWER);
        }
        sample(StepResult::BUS_ERROR);

        EXPECT_EQ(linesWith({"WARN", "lost: 5 reads failed in a row", "the last: bus error"}), 1U);
        EXPECT_EQ(linesWith({"WARN", "lost"}), 1U);
        EXPECT_EQ(m_listener.data.back().state, BaroState::LOST);
    }

    TEST_F(BaroManagerTest, AStepDeadlineCallOfAStepEndedSinceIsDropped)
    {
        ASSERT_TRUE(m_manager.init());
        pump();
        // The pass has taken the deadline when the probe ends.
        m_system.beforeNextCall(Action::Of([this] {
            m_backend.finish(StepResult::OK);
            pump();
        }));
        m_system.advance(STEP_DEADLINE);
        pump();
        EXPECT_EQ(m_backend.aborts, 0U);
        EXPECT_EQ(m_backend.configures, 1U);
        EXPECT_EQ(linesWith({"WARN"}), 0U);
    }

    TEST_F(BaroManagerTest, ManyReadDuesBeforeATurnMakeOneRead)
    {
        measuring();
        const std::size_t reads = m_backend.reads;
        // More read dues than the queue holds: the read due is a wake-up, kept at one.
        constexpr int PERIODS = 3 * static_cast<int>(BaroManager::QUEUE_CAPACITY);

        m_logical.advance(PERIODS * READ_PERIOD);

        EXPECT_EQ(m_events.pending(), 1U);
        EXPECT_EQ(m_events.refusedCount(), 0U);
        pump();
        EXPECT_EQ(m_backend.reads, reads + 1);
    }

    TEST_F(BaroManagerSmallQueueTest, AReadDueRefusedIsPostedAtTheNextOne)
    {
        // The end of the probe fills the queue: the read due is refused, and counted.
        ASSERT_TRUE(m_manager.init());
        pump();
        m_backend.finish(StepResult::OK);
        m_logical.advance(READ_PERIOD);
        EXPECT_EQ(m_events.refusedCount(), 1U);

        pump();
        m_backend.finish(StepResult::OK);
        pump();

        // The flag of the read due refused was cleared: the next one is posted, and read.
        m_logical.advance(READ_PERIOD);
        EXPECT_EQ(m_events.pending(), 1U);
        pump();
        EXPECT_EQ(m_backend.reads, 1U);
        EXPECT_EQ(m_events.refusedCount(), 1U);
    }

} // namespace
} // namespace quadrille::baro
