#include "capture_log_sink.hpp"
#include "recording_rc_listener.hpp"
#include "silent_telemetry.hpp"

#include "diag/services/diag_manager.hpp"
#include "rc/constants/rc_constants.hpp"
#include "rc/linux/abs_rc_script_listener.hpp"
#include "rc/linux/rc_script_step.hpp"
#include "rc/linux/scripted_rc_backend.hpp"
#include "rc/models/rc_channels.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/services/rc_manager.hpp"
#include "rc/types/rc_event.hpp"
#include "rc/types/rc_state.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>
#include <act_timer/timer_manager.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

namespace quadrille::rc
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the widths and
    // the lengths are the scripts themselves

    using std::chrono::milliseconds;
    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;
    using Time = act::os::Clock::time_point;

    /** @brief The channels of a frame whose throttle alone is set, the others at their low end */
    RcChannels throttleAt(std::uint16_t throttle)
    {
        RcChannels channels{};
        channels.fill(CHANNEL_MIN_US);
        channels.at(THROTTLE_CHANNEL - 1) = throttle;
        return channels;
    }

    /** @brief A script that holds the throttle down for 14 ms, then brings it up over 70 ms */
    std::vector<RcScriptStep> waitsThenClimbs()
    {
        return {
            {.name = "waits", .length = 14ms, .start = throttleAt(1000), .end = throttleAt(1000)},
            {.name = "climbs", .length = 70ms, .start = throttleAt(1000), .end = throttleAt(2000)}};
    }

    /** @brief Keeps what the script tells, each at its time since this was made */
    class RecordingScriptListener final : public AbsRcScriptListener
    {
      public:
        explicit RecordingScriptListener(const act::timer::ManualTimerManager &logical)
            : m_logical(logical),
              m_origin(logical.now())
        {
        }

        void onStepStarted(std::size_t step) override
        {
            started.push_back(step);
            startedAt.push_back(now());
        }

        void onScriptOver() override
        {
            EXPECT_FALSE(overAt.has_value()) << "told twice";
            overAt = now();
        }

        std::vector<std::size_t> started;    ///< The steps told, in order
        std::vector<milliseconds> startedAt; ///< When each was
        std::optional<milliseconds> overAt;  ///< When the end was; empty before

      private:
        [[nodiscard]] milliseconds now() const
        {
            return std::chrono::duration_cast<milliseconds>(m_logical.now() - m_origin);
        }

        const act::timer::ManualTimerManager &m_logical;
        const Time m_origin;
    };

    /** @brief The listener of rc: keeps each frame, and does what the test says at each beat */
    class RecordingBackendListener final : public AbsRcBackendListener
    {
      public:
        void onReceivedFromInterrupt() override
        {
            whenTold();
        }

        void onFrame(const RcChannels &channels) override
        {
            frames.push_back(channels);
        }

        void onFrameDropped() override
        {
            ADD_FAILURE() << "a script drops no frame";
        }

        void onSourceChanged() override
        {
            ADD_FAILURE() << "a script is the only radio";
        }

        std::function<void()> whenTold{[] {}}; ///< Run at each beat
        std::vector<RcChannels> frames;        ///< The frames, in order
    };

    /** @brief The backend alone: a frame is taken at each beat, as rc does */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class ScriptedRcBackendTest : public ::testing::Test
    {
      protected:
        /**
         * @param steps The script
         * @param start The time of the logical clock when the backend is made
         */
        explicit ScriptedRcBackendTest(std::vector<RcScriptStep> steps = waitsThenClimbs(),
                                       Time start = {})
            : m_steps(std::move(steps)),
              m_logical(start)
        {
        }

        void SetUp() override
        {
            m_radio.whenTold = [this] { m_backend.take(); };
            ASSERT_EQ(m_backend.start(m_radio), AbsRcBackend::StartResult::OK);
        }

        /** @return The throttle of each frame, in order */
        [[nodiscard]] std::vector<int> throttles() const
        {
            std::vector<int> widths;
            widths.reserve(m_radio.frames.size());
            for (const RcChannels &channels : m_radio.frames)
            {
                widths.push_back(channels.at(THROTTLE_CHANNEL - 1));
            }
            return widths;
        }

        const std::vector<RcScriptStep> m_steps;
        act::timer::ManualTimerManager m_logical;
        act::timer::ManualTimerManager m_system;
        RecordingScriptListener m_script{m_logical};
        RecordingBackendListener m_radio;
        ScriptedRcBackend m_backend{m_logical, m_steps, m_script};
    };

    TEST_F(ScriptedRcBackendTest, ARampGoesInAStraightLine)
    {
        m_logical.advance(98ms); // fourteen beats

        EXPECT_EQ(throttles(),
                  (std::vector<int>{1000,
                                    1000,
                                    1000,
                                    1100,
                                    1200,
                                    1300,
                                    1400,
                                    1500,
                                    1600,
                                    1700,
                                    1800,
                                    1900,
                                    2000,
                                    2000}));
        EXPECT_EQ(m_script.started, (std::vector<std::size_t>{0, 1}));
        EXPECT_EQ(m_script.startedAt, (std::vector<milliseconds>{7ms, 21ms}));
        EXPECT_EQ(m_script.overAt, 91ms);
    }

    TEST_F(ScriptedRcBackendTest, NothingBeatsWhileTheLogicalClockStands)
    {
        m_system.advance(1s);

        EXPECT_TRUE(m_radio.frames.empty());
    }

    TEST_F(ScriptedRcBackendTest, ATakeBetweenTwoBeatsGivesTheSameFrame)
    {
        m_logical.advance(28ms);
        m_backend.take(); // the timer of the loss of rc asks for one

        EXPECT_EQ(throttles(), (std::vector<int>{1000, 1000, 1000, 1100, 1100}));

        // Nor does it move the frames that follow, nor tell a step again.
        m_logical.advance(7ms);

        EXPECT_EQ(throttles().back(), 1200);
        EXPECT_EQ(m_script.started, (std::vector<std::size_t>{0, 1}));
    }

    TEST_F(ScriptedRcBackendTest, ATakeBeforeTheFirstBeatGivesTheFirstFrame)
    {
        m_backend.take();
        m_logical.advance(28ms);

        EXPECT_EQ(throttles(), (std::vector<int>{1000, 1000, 1000, 1000, 1100}));
        EXPECT_EQ(m_script.started, (std::vector<std::size_t>{0, 1}));
    }

    TEST_F(ScriptedRcBackendTest, BeatsThatNobodyTookMoveTheScriptAllTheSame)
    {
        m_radio.whenTold = [] {};
        m_logical.advance(28ms); // four beats, as while rc is not running yet

        m_backend.take();

        EXPECT_EQ(throttles(), (std::vector<int>{1100}));
        EXPECT_EQ(m_script.started, (std::vector<std::size_t>{0, 1}));
        EXPECT_EQ(m_script.startedAt, (std::vector<milliseconds>{28ms, 28ms}));
    }

    TEST_F(ScriptedRcBackendTest, TheLastFrameGoesOnAfterTheEnd)
    {
        m_logical.advance(1050ms);

        EXPECT_EQ(m_radio.frames.size(), 150U);
        EXPECT_EQ(m_radio.frames.back(), throttleAt(2000));
        // Told once: the listener of the tests checks it.
        EXPECT_EQ(m_script.overAt, 91ms);
        EXPECT_EQ(m_script.started, (std::vector<std::size_t>{0, 1}));
        EXPECT_EQ(m_backend.counters().validFrames, 150U);
        EXPECT_EQ(m_backend.counters().droppedFrames, 0U);
    }

    TEST_F(ScriptedRcBackendTest, NothingIsToldOnceStopped)
    {
        m_logical.advance(28ms);

        m_backend.stop();
        m_logical.advance(1s);

        EXPECT_EQ(m_radio.frames.size(), 4U);
        EXPECT_EQ(m_script.started, (std::vector<std::size_t>{0, 1}));
        EXPECT_FALSE(m_script.overAt.has_value());

        m_backend.stop();
    }

    TEST_F(ScriptedRcBackendTest, StopWaitsForTheBeatInProgress)
    {
        act::timer::TimerManager timers;
        timers.start({.name = "timers"});
        std::atomic<int> started{0};
        std::atomic<int> ended{0};
        RecordingBackendListener radio;
        radio.whenTold = [&] {
            ++started;
            started.notify_all();
            std::this_thread::sleep_for(30ms);
            ++ended;
        };
        ScriptedRcBackend backend{timers, m_steps, m_script};
        ASSERT_EQ(backend.start(radio), AbsRcBackend::StartResult::OK);
        started.wait(0);

        backend.stop();

        EXPECT_EQ(ended.load(), started.load());
    }

    /** @brief Steps whose starts and ends are between two beats, one of them shorter than a beat */
    class ScriptedRcBackendShortStepTest : public ScriptedRcBackendTest
    {
      protected:
        ScriptedRcBackendShortStepTest()
            : ScriptedRcBackendTest({{.name = "8 ms",
                                      .length = 8ms,
                                      .start = throttleAt(1100),
                                      .end = throttleAt(1100)},
                                     {.name = "3 ms",
                                      .length = 3ms,
                                      .start = throttleAt(1200),
                                      .end = throttleAt(1200)},
                                     {.name = "14 ms",
                                      .length = 14ms,
                                      .start = throttleAt(1300),
                                      .end = throttleAt(1300)}})
        {
        }
    };

    TEST_F(ScriptedRcBackendShortStepTest, AStepShorterThanABeatIsToldWithTheNext)
    {
        m_logical.advance(35ms);

        EXPECT_EQ(m_script.started, (std::vector<std::size_t>{0, 1, 2}));
        EXPECT_EQ(m_script.startedAt, (std::vector<milliseconds>{7ms, 21ms, 21ms}));
        EXPECT_EQ(m_script.overAt, 35ms);
        // The short one is told, and never sent.
        EXPECT_EQ(throttles(), (std::vector<int>{1100, 1100, 1300, 1300, 1300}));
    }

    /** @brief The logical clock far from zero, as a drone that joins a Gazebo that ran finds it */
    class ScriptedRcBackendFarClockTest : public ScriptedRcBackendTest
    {
      protected:
        ScriptedRcBackendFarClockTest()
            : ScriptedRcBackendTest(waitsThenClimbs(), Time{100s})
        {
        }
    };

    TEST_F(ScriptedRcBackendFarClockTest, ALogicalClockFarFromZeroChangesNothing)
    {
        m_logical.advance(98ms);

        EXPECT_EQ(throttles(),
                  (std::vector<int>{1000,
                                    1000,
                                    1000,
                                    1100,
                                    1200,
                                    1300,
                                    1400,
                                    1500,
                                    1600,
                                    1700,
                                    1800,
                                    1900,
                                    2000,
                                    2000}));
        EXPECT_EQ(m_script.startedAt, (std::vector<milliseconds>{7ms, 21ms}));
        EXPECT_EQ(m_script.overAt, 91ms);
    }

    /** @brief A ramp whose channels move by different amounts, one down, then a step elsewhere */
    class ScriptedRcBackendChannelsTest : public ScriptedRcBackendTest
    {
      protected:
        ScriptedRcBackendChannelsTest()
            : ScriptedRcBackendTest({{.name = "ramp",
                                      .length = 21ms,
                                      .start = {1500,
                                                2000,
                                                1000,
                                                1500,
                                                2000,
                                                1000,
                                                1000,
                                                1000,
                                                1000,
                                                1000,
                                                1000,
                                                1000,
                                                1000,
                                                1000},
                                      .end = {1600,
                                              1000,
                                              1001,
                                              1500,
                                              2000,
                                              1000,
                                              1000,
                                              1000,
                                              1000,
                                              1000,
                                              1000,
                                              1000,
                                              1000,
                                              1300}},
                                     {.name = "elsewhere",
                                      .length = 7ms,
                                      .start = throttleAt(1700),
                                      .end = throttleAt(1700)}})
        {
        }
    };

    TEST_F(ScriptedRcBackendChannelsTest, EachChannelGoesItsOwnWayToTheNearestMicrosecond)
    {
        m_logical.advance(28ms);

        const std::vector<RcChannels> expected{
            {1500, 2000, 1000, 1500, 2000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000},
            {1533, 1667, 1000, 1500, 2000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1100},
            {1567, 1333, 1001, 1500, 2000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1200},
            throttleAt(1700)};
        EXPECT_EQ(m_radio.frames, expected);
    }

    /** @brief The backend under rc, whose thread is run by the test, as the steps of the
     *         simulation run it */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class ScriptedRcBackendInRcTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_manager.init());
            m_events.start(m_manager);
        }

        /** @brief Let a clock run, and rc handle what is posted at each of its milliseconds */
        void run(act::timer::ManualTimerManager &clock, milliseconds duration)
        {
            for (milliseconds passed{0}; passed < duration; passed += 1ms)
            {
                clock.advance(1ms);
                m_events.runUntilIdle();
            }
        }

        /** @return The throttle that the last frame told by rc had */
        [[nodiscard]] int lastThrottle() const
        {
            return m_listener.data.back().channels.value_or(RcChannels{}).at(THROTTLE_CHANNEL - 1);
        }

        const std::vector<RcScriptStep> m_steps{waitsThenClimbs()};
        act::timer::ManualTimerManager m_logical;
        act::timer::ManualTimerManager m_system;
        time::Clocks m_clocks{.system = m_system, .logical = m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_clocks, m_sink};
        act::ao::ManualActiveObject<RcEvent> m_events{RcManager::QUEUE_CAPACITY};
        telemetry::SilentTelemetry m_telemetry{m_diag};
        RecordingRcListener m_listener;
        std::array<AbsRcListener *, 1> m_listeners{&m_listener};
        RecordingScriptListener m_script{m_logical};
        ScriptedRcBackend m_backend{m_logical, m_steps, m_script};
        RcManager m_manager{m_clocks, m_diag, m_telemetry.root(), m_events, m_backend, m_listeners};
    };

    TEST_F(ScriptedRcBackendInRcTest, TheLinkIsKeptWhileTheLogicalClockStands)
    {
        run(m_logical, 28ms);
        ASSERT_FALSE(m_listener.data.empty());
        const std::size_t before = m_listener.data.size();

        run(m_system, 1s); // as while Gazebo is paused

        // One frame each time the timer of the loss ends, the same: the script waits too.
        EXPECT_EQ(m_listener.data.size(), before + 5);
        EXPECT_TRUE(std::ranges::all_of(m_listener.data, [](const RcData &data) {
            return data.state == RcState::RECEIVING;
        }));
        EXPECT_EQ(lastThrottle(), 1100);

        run(m_logical, 7ms);

        EXPECT_EQ(lastThrottle(), 1200);
        EXPECT_EQ(m_script.startedAt, (std::vector<milliseconds>{7ms, 21ms}));
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::rc
