#include "capture_log_sink.hpp"
#include "fake_imu_backend.hpp"
#include "recording_imu_listener.hpp"

#include "diag/services/diag_manager.hpp"
#include "imu/constants/imu_timings.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/imu_measures.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_backend.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/types/axis.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
#include "imu/types/step_result.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_foundation/pointer_callback.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::imu
{
namespace
{

    using std::chrono::milliseconds;

    /** @brief An action that a timer manager runs once, at one of its hooks */
    using Action = act::foundation::PointerCallback<>;

    constexpr int RETRIES = 10;
    constexpr int COMPASS_FAILURES = 5;
    constexpr int FLAKY_READS = 3;

    /** @brief The measures the backend gives, each axis its own value */
    constexpr ImuMeasures MEASURES{
        .angularRate = Vector3{.x = 1.0F, .y = 2.0F, .z = 3.0F},
        .acceleration = Vector3{.x = 4.0F, .y = 5.0F, .z = 6.0F},
    };

    /** @brief The field the backend gives, each axis its own value */
    constexpr Vector3 FIELD{.x = 7.0F, .y = 8.0F, .z = 9.0F};

    /** @brief What corrects the measures in a drone: each sensor its own offset, and the X of the
     *         sensors to the left, their Z up */
    constexpr ImuConfig DRONE_CONFIG{
        .gyroscope = {.offset = {.x = 0.5F, .y = 0.5F, .z = 0.5F},
                      .scale = {.x = 2.0F, .y = 2.0F, .z = 2.0F}},
        .accelerometer = {.offset = {.x = 1.0F, .y = 1.0F, .z = 1.0F},
                          .scale = {.x = 1.0F, .y = 1.0F, .z = 1.0F}},
        .compass = {.offset = {.x = 2.0F, .y = 2.0F, .z = 2.0F},
                    .scale = {.x = 3.0F, .y = 3.0F, .z = 3.0F}},
        .mounting = {.forward = Axis::MINUS_Y, .left = Axis::PLUS_X, .up = Axis::PLUS_Z},
        .up = {},
    };

    /** @brief MEASURES and FIELD once corrected by DRONE_CONFIG */
    constexpr Vector3 DRONE_RATE{.x = -3.0F, .y = 1.0F, .z = 5.0F};
    constexpr Vector3 DRONE_ACCELERATION{.x = -4.0F, .y = 3.0F, .z = 5.0F};
    constexpr Vector3 DRONE_FIELD{.x = -18.0F, .y = 15.0F, .z = 21.0F};

    /** @brief Check a measure against the one expected */
    void expectVector(const std::optional<Vector3> &actual, const std::optional<Vector3> &expected)
    {
        ASSERT_EQ(actual.has_value(), expected.has_value());
        if (actual.has_value() && expected.has_value())
        {
            EXPECT_FLOAT_EQ(actual->x, expected->x);
            EXPECT_FLOAT_EQ(actual->y, expected->y);
            EXPECT_FLOAT_EQ(actual->z, expected->z);
        }
    }

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class ImuManagerTest : public ::testing::Test
    {
      protected:
        /**
         * @param capacity The most events the object of imu holds, the one handled included
         * @param config What corrects the measures: nothing, unless the test says otherwise
         */
        explicit ImuManagerTest(std::size_t capacity = ImuManager::QUEUE_CAPACITY,
                                const ImuConfig &config = {})
            : m_events(capacity),
              m_manager({.system = m_system, .logical = m_logical},
                        m_diag,
                        m_events,
                        m_backend,
                        m_listener,
                        config)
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

        /** @brief End the probe, then the configuration, both OK */
        void configured()
        {
            m_backend.finish(StepResult::OK);
            pump();
            m_backend.finish(StepResult::OK);
            pump();
        }

        /** @brief Start the manager, probe and configure the IMU, then its first sample, read OK:
         *         MEASURING */
        void measuring()
        {
            ASSERT_TRUE(m_manager.init());
            pump();
            configured();
            sample(StepResult::OK);
            ASSERT_FALSE(m_listener.data.empty());
            ASSERT_EQ(m_listener.data.back().state, ImuState::MEASURING);
        }

        /** @brief Start the manager, and lose the IMU: its probe does not answer */
        void lost()
        {
            ASSERT_TRUE(m_manager.init());
            pump();
            m_backend.finish(StepResult::NO_ANSWER);
            pump();
            ASSERT_FALSE(m_listener.data.empty());
            ASSERT_EQ(m_listener.data.back().state, ImuState::LOST);
        }

        /** @brief From MEASURING, lose the IMU by its watchdog, then probe and configure it again,
         *         and read its first sample: MEASURING again */
        void lostAndBack()
        {
            m_logical.advance(WATCHDOG);
            pump();
            ASSERT_EQ(m_listener.data.back().state, ImuState::LOST);
            m_system.advance(RETRY_DELAY);
            pump();
            configured();
            sample(StepResult::OK);
            ASSERT_EQ(m_listener.data.back().state, ImuState::MEASURING);
        }

        /** @brief End the probe and the configuration OK, then let the watchdog fire: no data
         *         ready came */
        void configuredWithoutDataReady()
        {
            configured();
            m_logical.advance(WATCHDOG);
            pump();
        }

        /** @brief A data ready, then the end of its read */
        void sample(StepResult result)
        {
            m_backend.fireDataReady();
            pump();
            m_backend.finish(result);
            pump();
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_sink};
        act::ao::ManualActiveObject<ImuEvent> m_events;
        FakeImuBackend m_backend;
        RecordingImuListener m_listener;
        ImuManager m_manager;
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class ImuManagerOfTheDroneTest : public ImuManagerTest
    {
      protected:
        /** @brief The measures are corrected as in a drone */
        ImuManagerOfTheDroneTest()
            : ImuManagerTest(ImuManager::QUEUE_CAPACITY, DRONE_CONFIG)
        {
        }
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class ImuManagerMirroredTest : public ImuManagerTest
    {
      protected:
        /** @brief The mounting is a mirror, which no board can be */
        ImuManagerMirroredTest()
            : ImuManagerTest(ImuManager::QUEUE_CAPACITY,
                             {.gyroscope = {},
                              .accelerometer = {},
                              .compass = {},
                              .mounting = {.left = Axis::MINUS_Y},
                              .up = {}})
        {
        }
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class ImuManagerSmallQueueTest : public ImuManagerTest
    {
      protected:
        /** @brief The object of imu holds one event: the one handled, or one waiting */
        ImuManagerSmallQueueTest()
            : ImuManagerTest(1)
        {
        }
    };

    TEST_F(ImuManagerTest, InitPostsTheStartThenStartsTheBackend)
    {
        EXPECT_TRUE(m_manager.init());
        EXPECT_EQ(m_backend.starts, 1U);
        // The machine starts in the handler, not in init().
        EXPECT_EQ(m_events.pending(), 1U);
        EXPECT_EQ(m_backend.probes, 0U);

        pump();

        EXPECT_EQ(m_backend.probes, 1U);
        ASSERT_EQ(m_listener.data.size(), 1U);
        EXPECT_EQ(m_listener.data[0].state, ImuState::STARTING);
    }

    TEST_F(ImuManagerTest, InitFailsWithoutADataReady)
    {
        m_backend.startResult = AbsImuBackend::StartResult::NO_DATA_READY;

        EXPECT_FALSE(m_manager.init());
        // The program does not start the object of a manager whose init() failed: the start stays
        // in its queue, and nothing is handled.
        EXPECT_EQ(m_events.pending(), 1U);

        EXPECT_EQ(m_backend.probes, 0U);
        EXPECT_TRUE(m_listener.data.empty());
        EXPECT_EQ(m_sink.linesWith({"ERROR", "data ready"}), 1U);
    }

    TEST_F(ImuManagerTest, ReachesMeasuringAndGivesSamples)
    {
        m_backend.measuresValue = MEASURES;
        measuring();

        m_logical.advance(milliseconds{2});
        m_backend.fireDataReady();
        // The time of the sample is read at its data ready, not when the task runs.
        m_logical.advance(milliseconds{1});
        pump();
        EXPECT_EQ(m_backend.reads, 2U);

        // A data ready while the read runs: no second read, the sample missed.
        m_backend.fireDataReady();
        pump();
        EXPECT_EQ(m_backend.reads, 2U);
        EXPECT_EQ(m_manager.missedSamples(), 1U);

        m_backend.finish(StepResult::OK);
        pump();

        const ImuData &data = m_listener.data.back();
        EXPECT_EQ(data.state, ImuState::MEASURING);
        EXPECT_EQ(data.time, act::os::Clock::time_point{milliseconds{2}});
        expectVector(data.measures.angularRate, MEASURES.angularRate);
        expectVector(data.measures.acceleration, MEASURES.acceleration);
    }

    TEST_F(ImuManagerTest, ATurnTellsTheCompassAfterItsSample)
    {
        measuring();
        m_backend.compassTurnValue = true;
        m_backend.fieldValue = FIELD;
        m_logical.advance(milliseconds{2});
        m_backend.fireDataReady();
        m_logical.advance(milliseconds{1});
        pump();

        m_backend.finish(StepResult::OK);
        pump();

        ASSERT_EQ(m_listener.compass.size(), 1U);
        const CompassData &compass = m_listener.compass.back();
        EXPECT_EQ(compass.state, CompassState::MEASURING);
        expectVector(compass.magneticField, FIELD);
        // The time of its sample, told just before it.
        EXPECT_EQ(compass.time, act::os::Clock::time_point{milliseconds{2}});
        EXPECT_EQ(m_listener.data.back().time, compass.time);
        EXPECT_EQ(m_listener.dataBeforeCompass.back(), m_listener.data.size());
    }

    TEST_F(ImuManagerTest, NoCompassOutOfItsTurns)
    {
        m_backend.fieldValue = FIELD;
        measuring();

        sample(StepResult::OK);
        lostAndBack();

        EXPECT_TRUE(m_listener.compass.empty());
    }

    TEST_F(ImuManagerTest, AFailedReadTellsNoCompass)
    {
        measuring();
        m_backend.compassTurnValue = true;
        m_backend.fieldValue = FIELD;

        for (std::uint32_t i = 0; i < READ_FAILURES; ++i)
        {
            sample(StepResult::NO_ANSWER);
        }

        ASSERT_EQ(m_listener.data.back().state, ImuState::LOST);
        EXPECT_TRUE(m_listener.compass.empty());
    }

    TEST_F(ImuManagerTest, ACompassThatFailsIsLostThenBack)
    {
        measuring();
        m_backend.compassTurnValue = true;
        m_backend.fieldValue = FIELD;

        // Whatever field the backend holds, none is told while LOST.
        m_backend.compassValue = StepResult::NO_ANSWER;
        sample(StepResult::OK);
        m_backend.compassValue = StepResult::OK;
        sample(StepResult::OK);

        ASSERT_EQ(m_listener.compass.size(), 2U);
        EXPECT_EQ(m_listener.compass[0].state, CompassState::LOST);
        EXPECT_FALSE(m_listener.compass[0].magneticField.has_value());
        EXPECT_EQ(m_listener.compass[1].state, CompassState::MEASURING);
        expectVector(m_listener.compass[1].magneticField, FIELD);
        // The IMU does not follow its compass.
        EXPECT_EQ(m_listener.data.back().state, ImuState::MEASURING);
    }

    TEST_F(ImuManagerTest, AnOverflowKeepsTheCompassMeasuring)
    {
        measuring();
        m_backend.compassTurnValue = true;

        sample(StepResult::OK);

        ASSERT_EQ(m_listener.compass.size(), 1U);
        EXPECT_EQ(m_listener.compass[0].state, CompassState::MEASURING);
        EXPECT_FALSE(m_listener.compass[0].magneticField.has_value());
    }

    TEST_F(ImuManagerOfTheDroneTest, TheMeasuresAreCorrected)
    {
        m_backend.measuresValue = MEASURES;

        measuring();

        const ImuMeasures &measures = m_listener.data.back().measures;
        expectVector(measures.angularRate, DRONE_RATE);
        expectVector(measures.acceleration, DRONE_ACCELERATION);
    }

    TEST_F(ImuManagerOfTheDroneTest, TheFieldIsCorrected)
    {
        measuring();
        m_backend.compassTurnValue = true;
        m_backend.fieldValue = FIELD;

        sample(StepResult::OK);

        ASSERT_EQ(m_listener.compass.size(), 1U);
        expectVector(m_listener.compass[0].magneticField, DRONE_FIELD);
    }

    TEST_F(ImuManagerOfTheDroneTest, AnEmptyMeasureStaysEmpty)
    {
        m_backend.measuresValue = MEASURES;
        measuring();
        m_backend.compassTurnValue = true;

        sample(StepResult::OK);
        m_backend.measuresValue = {};
        sample(StepResult::OK);

        ASSERT_EQ(m_listener.compass.size(), 2U);
        EXPECT_FALSE(m_listener.compass[0].magneticField.has_value());
        EXPECT_FALSE(m_listener.data.back().measures.angularRate.has_value());
        EXPECT_FALSE(m_listener.data.back().measures.acceleration.has_value());
    }

    TEST_F(ImuManagerMirroredTest, AConfigurationThatIsNotValidDoesNotStart)
    {
        EXPECT_FALSE(m_manager.init());
        pump();

        EXPECT_EQ(m_backend.starts, 0U);
        EXPECT_EQ(m_backend.probes, 0U);
        EXPECT_EQ(m_sink.linesWith({"not started", "configuration"}), 1U);
    }

    TEST_F(ImuManagerTest, AFailedReadGivesNoValues)
    {
        m_backend.measuresValue = MEASURES;
        measuring();
        const std::size_t before = m_listener.data.size();

        sample(StepResult::NO_ANSWER);

        ASSERT_EQ(m_listener.data.size(), before + 1);
        const ImuData &data = m_listener.data.back();
        EXPECT_EQ(data.state, ImuState::MEASURING);
        EXPECT_FALSE(data.measures.angularRate.has_value());
        EXPECT_FALSE(data.measures.acceleration.has_value());
    }

    TEST_F(ImuManagerTest, AStepPastItsDeadlineIsAborted)
    {
        ASSERT_TRUE(m_manager.init());
        pump();

        m_system.advance(STEP_DEADLINE - milliseconds{1});
        pump();
        EXPECT_EQ(m_backend.aborts, 0U);

        m_system.advance(milliseconds{1});
        pump();

        EXPECT_EQ(m_backend.aborts, 1U);
        EXPECT_EQ(m_listener.data.back().state, ImuState::LOST);
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost"}), 1U);
    }

    TEST_F(ImuManagerTest, StepDoneBeforeTheDeadlineWins)
    {
        ASSERT_TRUE(m_manager.init());
        pump();

        // Both are posted before the task runs: the end was first.
        m_backend.finish(StepResult::OK);
        m_system.advance(STEP_DEADLINE);
        pump();

        EXPECT_EQ(m_backend.aborts, 0U);
        EXPECT_EQ(m_backend.configures, 1U);
        EXPECT_EQ(m_listener.data.back().state, ImuState::STARTING);
    }

    TEST_F(ImuManagerTest, AnEndDuringAbortIsDropped)
    {
        // The probe past its deadline ends during its abort: LOST all the same.
        ASSERT_TRUE(m_manager.init());
        pump();
        m_backend.finishDuringAbort = true;
        m_system.advance(STEP_DEADLINE);
        pump();
        EXPECT_EQ(m_backend.aborts, 1U);
        EXPECT_EQ(m_listener.data.back().state, ImuState::LOST);
        pump();
        EXPECT_EQ(m_backend.configures, 0U);

        // Back to MEASURING; a read past its deadline ends during its abort, while the next data
        // ready is already there: the next read starts, and the end of the read aborted is not its
        // end.
        m_backend.finishDuringAbort = false;
        m_system.advance(RETRY_DELAY);
        pump();
        configured();
        m_backend.measuresValue = MEASURES;
        m_backend.fireDataReady();
        pump();
        ASSERT_EQ(m_listener.data.back().state, ImuState::MEASURING);
        const std::size_t before = m_listener.data.size();

        m_backend.finishDuringAbort = true;
        m_system.advance(STEP_DEADLINE);
        m_backend.fireDataReady();
        pump();

        EXPECT_EQ(m_backend.aborts, 2U);
        EXPECT_EQ(m_backend.reads, 2U);
        // The read aborted gives a sample without values, and the next read has not ended.
        ASSERT_EQ(m_listener.data.size(), before + 1);
        EXPECT_FALSE(m_listener.data.back().measures.angularRate.has_value());
    }

    TEST_F(ImuManagerTest, TheWatchdogIsOnTheLogicalClock)
    {
        measuring();

        m_system.advance(std::chrono::seconds{1});
        pump();
        EXPECT_EQ(m_listener.data.back().state, ImuState::MEASURING);

        m_logical.advance(WATCHDOG);
        pump();

        EXPECT_EQ(m_listener.data.back().state, ImuState::LOST);
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost", "no data ready"}), 1U);
    }

    TEST_F(ImuManagerTest, TheRetryIsOnTheSystemClock)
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

    TEST_F(ImuManagerTest, PlugBackRecovers)
    {
        lost();

        m_system.advance(RETRY_DELAY);
        pump();
        configured();
        // MEASURING is told at the first data ready.
        EXPECT_EQ(m_listener.data.back().state, ImuState::LOST);
        m_backend.fireDataReady();
        pump();

        ASSERT_EQ(m_listener.data.size(), 3U);
        EXPECT_EQ(m_listener.data[0].state, ImuState::STARTING);
        EXPECT_EQ(m_listener.data[1].state, ImuState::LOST);
        EXPECT_EQ(m_listener.data[2].state, ImuState::MEASURING);
        EXPECT_EQ(m_sink.linesWith({"INFO", "back"}), 1U);
    }

    TEST_F(ImuManagerTest, RetriesDoNotFloodTheLog)
    {
        // Each probe fails at once: the IMU is LOST from the start.
        m_backend.immediate = StepResult::NO_ANSWER;
        ASSERT_TRUE(m_manager.init());
        pump();
        // The listener is told the start before the step that fails at once.
        ASSERT_EQ(m_listener.data.size(), 2U);
        EXPECT_EQ(m_listener.data[0].state, ImuState::STARTING);
        EXPECT_EQ(m_listener.data[1].state, ImuState::LOST);

        for (int i = 0; i < RETRIES; ++i)
        {
            m_system.advance(RETRY_DELAY);
            pump();
        }

        EXPECT_EQ(m_backend.probes, 1U + RETRIES);
        EXPECT_EQ(m_sink.linesWith({"WARN"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"DEBUG"}), static_cast<std::size_t>(RETRIES));

        // The end of the run, with how many failed.
        m_backend.immediate = StepResult::OK;
        m_system.advance(RETRY_DELAY);
        pump();
        configured();
        m_backend.fireDataReady();
        pump();
        EXPECT_EQ(m_listener.data.back().state, ImuState::MEASURING);
        EXPECT_EQ(m_sink.linesWith({"INFO", "back", "10"}), 1U);
    }

    TEST_F(ImuManagerTest, AMissingDataReadyDoesNotFloodTheLog)
    {
        // The chips answer, but no data ready comes, as when INTA is not wired.
        ASSERT_TRUE(m_manager.init());
        pump();
        configuredWithoutDataReady();
        for (int i = 0; i < RETRIES; ++i)
        {
            m_system.advance(RETRY_DELAY);
            pump();
            configuredWithoutDataReady();
        }

        EXPECT_EQ(m_backend.configures, 1U + RETRIES);
        EXPECT_EQ(m_sink.linesWith({"WARN"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost", "no data ready"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"DEBUG"}), static_cast<std::size_t>(RETRIES));
        EXPECT_EQ(m_sink.linesWith({"DEBUG", "no data ready"}), static_cast<std::size_t>(RETRIES));
        ASSERT_EQ(m_listener.data.size(), 2U);
        EXPECT_EQ(m_listener.data[0].state, ImuState::STARTING);
        EXPECT_EQ(m_listener.data[1].state, ImuState::LOST);

        // The data ready comes: the end of the run, with how many failed.
        m_system.advance(RETRY_DELAY);
        pump();
        configured();
        m_backend.fireDataReady();
        pump();
        EXPECT_EQ(m_listener.data.back().state, ImuState::MEASURING);
        EXPECT_EQ(m_sink.linesWith({"INFO", "back", "10"}), 1U);
    }

    TEST_F(ImuManagerTest, FailedReadsDoNotFloodTheLog)
    {
        measuring();

        for (int i = 0; i < FLAKY_READS; ++i)
        {
            sample(StepResult::NO_ANSWER);
            sample(StepResult::OK);
        }

        EXPECT_EQ(m_sink.linesWith({"WARN", "read failed: no answer"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"DEBUG", "read"}), 0U);
        EXPECT_EQ(m_listener.data.back().state, ImuState::MEASURING);

        // Lost, then MEASURING again: the first failed read is logged again.
        lostAndBack();
        sample(StepResult::NO_ANSWER);

        EXPECT_EQ(m_sink.linesWith({"WARN", "read failed: no answer"}), 2U);
        EXPECT_EQ(m_sink.linesWith({"DEBUG", "read"}), 0U);
    }

    TEST_F(ImuManagerTest, FailedReadsInARowLoseIt)
    {
        measuring();

        // The reads before the last fail for another reason than the last.
        for (std::uint32_t i = 0; i + 1 < READ_FAILURES; ++i)
        {
            sample(StepResult::NO_ANSWER);
        }
        sample(StepResult::BUS_ERROR);

        EXPECT_EQ(
            m_sink.linesWith({"WARN", "lost: 3 reads failed in a row", "the last: bus error"}),
            1U);
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost"}), 1U);
        EXPECT_EQ(m_listener.data.back().state, ImuState::LOST);
    }

    TEST_F(ImuManagerTest, ACompassFailureIsLoggedOnce)
    {
        measuring();

        m_backend.compassValue = StepResult::NO_ANSWER;
        for (int i = 0; i < COMPASS_FAILURES; ++i)
        {
            sample(StepResult::OK);
        }
        m_backend.compassValue = StepResult::OK;
        sample(StepResult::OK);

        EXPECT_EQ(m_sink.linesWith({"WARN", "compass"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"WARN",
                                    "compass failed: no answer",
                                    "the field stays empty until a read of the compass ends OK"}),
                  1U);
        EXPECT_EQ(m_sink.linesWith({"DEBUG", "compass"}), 0U);
        EXPECT_EQ(m_sink.linesWith({"INFO", "compass back after 5 reads without it"}), 1U);
    }

    TEST_F(ImuManagerTest, ACompassBackAtAConfigureCountsNoRead)
    {
        // The compass fails at the configure of the start, and no data ready comes: lost, with no
        // read.
        ASSERT_TRUE(m_manager.init());
        pump();
        m_backend.compassValue = StepResult::NO_ANSWER;
        configuredWithoutDataReady();
        ASSERT_EQ(m_listener.data.back().state, ImuState::LOST);

        // The configure of the next retry finds it.
        m_backend.compassValue = StepResult::OK;
        m_system.advance(RETRY_DELAY);
        pump();
        configured();

        EXPECT_EQ(m_sink.linesWith({"WARN", "compass failed: no answer"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"INFO", "compass back"}), 1U);
        EXPECT_EQ(m_sink.linesWith({"reads without it"}), 0U);
    }

    TEST_F(ImuManagerTest, AWatchdogCallOfAStartStoppedSinceIsDropped)
    {
        measuring();
        // The pass has taken the watchdog when a sample restarts it.
        m_logical.beforeNextCall(Action::Of([this] { sample(StepResult::OK); }));
        m_logical.advance(WATCHDOG);
        pump();
        EXPECT_EQ(m_listener.data.back().state, ImuState::MEASURING);
        EXPECT_EQ(m_sink.linesWith({"WARN", "lost"}), 0U);
    }

    TEST_F(ImuManagerSmallQueueTest, ADataReadyRefusedIsPostedAtTheNextOne)
    {
        // The start fills the queue: the data ready is refused, and counted.
        ASSERT_TRUE(m_manager.init());
        m_backend.fireDataReady();
        EXPECT_EQ(m_events.refusedCount(), 1U);

        pump();
        configured();

        // The flag of the data ready refused was cleared: the next one is posted, and read.
        m_backend.fireDataReady();
        EXPECT_EQ(m_events.pending(), 1U);
        pump();
        EXPECT_EQ(m_backend.reads, 1U);
        EXPECT_EQ(m_events.refusedCount(), 1U);
    }

} // namespace
} // namespace quadrille::imu
