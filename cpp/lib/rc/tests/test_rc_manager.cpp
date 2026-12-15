#include "capture_log_sink.hpp"
#include "fake_rc_backend.hpp"
#include "manual_clock_driver.hpp"
#include "manual_worker.hpp"
#include "recording_rc_listener.hpp"

#include "diag/services/diag_manager.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/services/rc_manager.hpp"
#include "rc/types/rc_state.hpp"
#include "rc/utilities/rc_scaling.hpp"
#include "time/services/time_manager.hpp"
#include "worker/services/abs_worker.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace quadrille::rc
{
namespace
{

    using std::chrono::milliseconds;

    /** @brief The loss timeout of the spec: pinned here, not read from the constant */
    constexpr milliseconds LOSS{200};
    constexpr milliseconds JUST_BEFORE_LOSS{199};
    constexpr milliseconds ONE_MS{1};
    constexpr milliseconds SILENCE{10000};
    constexpr milliseconds FRAME_PERIOD{7};
    constexpr int FRAMES_IN_A_SECOND = 142;
    constexpr milliseconds BEFORE_DROPS{50};
    constexpr milliseconds AFTER_DROPS{150};

    /** @brief Some channels, none at the ends, so that the commands tell them apart */
    constexpr RcChannels CHANNELS{
        1500, 1250, 1750, 1500, 2000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000};

    /** @brief A listener that writes what it is told, with itself, to a journal shared by several
     */
    class JournalListener final : public AbsRcListener
    {
      public:
        explicit JournalListener(std::vector<std::pair<const AbsRcListener *, RcData>> &journal)
            : m_journal(journal)
        {
        }

        void onRcData(const RcData &data) override
        {
            m_journal.emplace_back(this, data);
        }

      private:
        std::vector<std::pair<const AbsRcListener *, RcData>> &m_journal;
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class RcManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief Run the calls of the task asked so far, in the thread of the test */
        void pump()
        {
            m_worker.runPending();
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

        /** @brief A valid frame, taken */
        void frame()
        {
            m_backend.receive(CHANNELS);
            pump();
        }

        /** @brief A frame dropped, taken */
        void dropped()
        {
            m_backend.receiveDropped();
            pump();
        }

        /** @brief Let the system clock run, and take what its countdowns posted */
        void advance(milliseconds duration)
        {
            m_system.advance(duration);
            pump();
        }

        /** @brief Start the manager, and receive a first frame: RECEIVING */
        void receiving()
        {
            ASSERT_TRUE(m_manager.init());
            frame();
            ASSERT_EQ(m_first.data.back().state, RcState::RECEIVING);
        }

        /** @brief From RECEIVING, let the loss timeout pass: LOST */
        void lost()
        {
            advance(LOSS);
            ASSERT_EQ(m_first.data.back().state, RcState::LOST);
        }

        time::ManualClockDriver m_system;
        time::ManualClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_time, m_sink};
        worker::ManualWorker m_worker;
        FakeRcBackend m_backend;
        RecordingRcListener m_first;
        RecordingRcListener m_second;
        std::array<AbsRcListener *, 2> m_listeners{&m_first, &m_second};
        RcManager m_manager{m_time, m_diag, m_worker, m_backend, m_listeners};
    };

    TEST_F(RcManagerTest, InitStartsTheWorkerThenTheBackend)
    {
        EXPECT_TRUE(m_manager.init());

        EXPECT_EQ(m_backend.starts, 1U);
        // Nothing is asked of the backend until bytes come.
        pump();
        EXPECT_EQ(m_backend.takes, 0U);
        EXPECT_TRUE(m_first.data.empty());
    }

    TEST_F(RcManagerTest, AWorkerThatDoesNotStartFailsInit)
    {
        m_worker.startResult = worker::AbsWorker::StartResult::NO_CONTEXT;

        EXPECT_FALSE(m_manager.init());

        EXPECT_EQ(m_backend.starts, 0U);
        EXPECT_EQ(linesWith({"ERROR", "not started: no task"}), 1U);
    }

    TEST_F(RcManagerTest, ABackendThatDoesNotStartFailsInit)
    {
        m_backend.startResult = AbsRcBackend::StartResult::NO_LINE;

        EXPECT_FALSE(m_manager.init());

        EXPECT_EQ(m_backend.starts, 1U);
        EXPECT_EQ(linesWith({"ERROR", "not started: no line"}), 1U);
    }

    TEST_F(RcManagerTest, NoFrameStaysStartingAndLogsNothing)
    {
        ASSERT_TRUE(m_manager.init());

        advance(SILENCE);

        EXPECT_TRUE(m_first.data.empty());
        EXPECT_TRUE(m_second.data.empty());
        // Other components log their own start: only the lines of rc count.
        EXPECT_EQ(linesWith({"rc"}), 0U);
    }

    TEST_F(RcManagerTest, TheFirstFrameIsTheChangeThenTheFrame)
    {
        ASSERT_TRUE(m_manager.init());

        frame();

        ASSERT_EQ(m_first.data.size(), 2U);
        EXPECT_EQ(m_first.data[0].state, RcState::RECEIVING);
        EXPECT_FALSE(m_first.data[0].commands.has_value());
        EXPECT_FALSE(m_first.data[0].channels.has_value());
        EXPECT_EQ(m_first.data[1].state, RcState::RECEIVING);
        ASSERT_TRUE(m_first.data[1].commands.has_value());
        ASSERT_TRUE(m_first.data[1].channels.has_value());
        const RcCommands commands = m_first.data[1].commands.value_or(RcCommands{});
        const RcChannels channels = m_first.data[1].channels.value_or(RcChannels{});
        const RcCommands expected = scaling::commandsOf(CHANNELS);
        EXPECT_FLOAT_EQ(commands.roll, expected.roll);
        EXPECT_FLOAT_EQ(commands.pitch, expected.pitch);
        EXPECT_FLOAT_EQ(commands.yaw, expected.yaw);
        EXPECT_FLOAT_EQ(commands.throttle, expected.throttle);
        EXPECT_EQ(commands.armed, expected.armed);
        EXPECT_EQ(channels, CHANNELS);
        EXPECT_EQ(linesWith({"INFO", "receiving"}), 1U);
    }

    TEST_F(RcManagerTest, EveryListenerIsCalledInOrder)
    {
        // Two listeners that write to one journal, to see the order across both.
        std::vector<std::pair<const AbsRcListener *, RcData>> journal;
        JournalListener first{journal};
        JournalListener second{journal};
        std::array<AbsRcListener *, 2> listeners{&first, &second};
        RcManager manager{m_time, m_diag, m_worker, m_backend, listeners};
        ASSERT_TRUE(manager.init());

        frame();

        // The change to every listener, then the frame to every listener.
        ASSERT_EQ(journal.size(), 4U);
        EXPECT_EQ(journal[0].first, &first);
        EXPECT_FALSE(journal[0].second.commands.has_value());
        EXPECT_EQ(journal[1].first, &second);
        EXPECT_FALSE(journal[1].second.commands.has_value());
        EXPECT_EQ(journal[2].first, &first);
        EXPECT_TRUE(journal[2].second.commands.has_value());
        EXPECT_EQ(journal[3].first, &second);
        EXPECT_TRUE(journal[3].second.commands.has_value());
    }

    TEST_F(RcManagerTest, LostAfterTheTimeoutAndNotBefore)
    {
        receiving();
        const std::size_t told = m_first.data.size();

        advance(JUST_BEFORE_LOSS);
        EXPECT_EQ(m_first.data.size(), told);
        EXPECT_EQ(linesWith({"lost"}), 0U);

        advance(ONE_MS);
        ASSERT_EQ(m_first.data.size(), told + 1);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        EXPECT_FALSE(m_first.data.back().commands.has_value());
        EXPECT_FALSE(m_first.data.back().channels.has_value());
        EXPECT_EQ(linesWith({"WARN", "lost", "200 ms"}), 1U);

        // Lost once: nothing more while the radio stays silent.
        advance(SILENCE);
        EXPECT_EQ(m_first.data.size(), told + 1);
    }

    TEST_F(RcManagerTest, FramesKeepTheLinkUp)
    {
        receiving();

        for (int i = 0; i < FRAMES_IN_A_SECOND; ++i)
        {
            advance(FRAME_PERIOD);
            frame();
        }

        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);
        EXPECT_EQ(linesWith({"lost"}), 0U);
    }

    TEST_F(RcManagerTest, ReceivingAgainAfterALoss)
    {
        receiving();
        lost();
        const std::size_t told = m_first.data.size();

        frame();

        ASSERT_EQ(m_first.data.size(), told + 2);
        EXPECT_EQ(m_first.data[told].state, RcState::RECEIVING);
        EXPECT_FALSE(m_first.data[told].commands.has_value());
        EXPECT_TRUE(m_first.data[told + 1].commands.has_value());
        EXPECT_EQ(linesWith({"INFO", "receiving again"}), 1U);

        // The countdown runs again: a second loss.
        advance(LOSS);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        EXPECT_EQ(linesWith({"lost"}), 2U);
    }

    TEST_F(RcManagerTest, ALateEndOfTheCountdownIsIgnored)
    {
        receiving();
        const std::size_t told = m_first.data.size();

        // The countdown ends: it posts and wakes the task, which has not run yet.
        m_system.advance(LOSS);
        // A frame arrives before the wake-up runs.
        m_backend.receive(CHANNELS);
        pump();

        ASSERT_EQ(m_first.data.size(), told + 1);
        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);
        EXPECT_TRUE(m_first.data.back().commands.has_value());
        EXPECT_EQ(linesWith({"lost"}), 0U);

        // The countdown runs again from that frame.
        advance(JUST_BEFORE_LOSS);
        EXPECT_EQ(m_first.data.back().state, RcState::RECEIVING);
        advance(ONE_MS);
        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
    }

    TEST_F(RcManagerTest, TheLostLineCountsTheFramesDropped)
    {
        receiving();
        advance(BEFORE_DROPS);
        dropped();
        dropped();
        dropped();

        advance(AFTER_DROPS);

        EXPECT_EQ(m_first.data.back().state, RcState::LOST);
        EXPECT_EQ(linesWith({"WARN", "lost", "200 ms", "3 frames dropped"}), 1U);
    }

    TEST_F(RcManagerTest, TheFirstDroppedFrameSinceReceivingIsLoggedOnce)
    {
        receiving();

        dropped();
        dropped();
        dropped();
        EXPECT_EQ(linesWith({"WARN", "frame dropped"}), 1U);

        lost();
        frame();
        dropped();
        EXPECT_EQ(linesWith({"WARN", "frame dropped"}), 2U);
    }

} // namespace
} // namespace quadrille::rc
