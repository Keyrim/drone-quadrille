#include "sim/services/gazebo_clock_driver.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/services/timer.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <thread>

namespace quadrille::sim
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;
    using time::Duration;
    using time::LogicalClock;
    using time::TimeManager;

    /** @brief Owns a countdown and a timer on the logical clock, and counts their calls */
    class LogicalProbe
    {
      public:
        explicit LogicalProbe(TimeManager &time)
            : m_timeout(time.createTimeout<LogicalClock, &LogicalProbe::onTimeout>(*this)),
              m_timer(time.createTimer<LogicalClock, &LogicalProbe::onPeriod>(*this))
        {
        }

        time::Timeout &timeout()
        {
            return m_timeout;
        }

        time::Timer &timer()
        {
            return m_timer;
        }

        [[nodiscard]] int timeoutCalls() const
        {
            return m_timeoutCalls.load();
        }

        [[nodiscard]] int timerCalls() const
        {
            return m_timerCalls.load();
        }

      private:
        void onTimeout()
        {
            ++m_timeoutCalls;
        }

        void onPeriod()
        {
            ++m_timerCalls;
        }

        time::Timeout m_timeout;
        time::Timer m_timer;
        std::atomic<int> m_timeoutCalls{0};
        std::atomic<int> m_timerCalls{0};
    };

    /** @brief Wait, in real time, until a condition holds or a second has passed */
    bool waitFor(const std::function<bool()> &condition)
    {
        const auto end = std::chrono::steady_clock::now() + 1s;
        while (!condition())
        {
            if (std::chrono::steady_clock::now() > end)
            {
                return false;
            }
            std::this_thread::sleep_for(1ms);
        }
        return true;
    }

    class GazeboClockDriverTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
        }

        time::SteadyClockDriver m_system;
        GazeboClockDriver m_logical;
        TimeManager m_time{m_system, m_logical};
    };

    TEST_F(GazeboClockDriverTest, TimeIsTheSimulatedTime)
    {
        EXPECT_EQ(m_time.now<LogicalClock>().time_since_epoch(), Duration::zero());

        m_logical.onSimulatedTime(Duration{1500ms});

        EXPECT_EQ(m_time.now<LogicalClock>().time_since_epoch(), Duration{1500ms});
    }

    TEST_F(GazeboClockDriverTest, TimeNeverGoesBack)
    {
        m_logical.onSimulatedTime(Duration{2s});
        m_logical.onSimulatedTime(Duration{1s}); // a world reset in Gazebo, for example

        EXPECT_EQ(m_time.now<LogicalClock>().time_since_epoch(), Duration{2s});
    }

    TEST_F(GazeboClockDriverTest, PausedNothingIsCalled)
    {
        LogicalProbe probe{m_time};
        probe.timeout().start(10ms);

        // Gazebo paused: real time passes, the simulated time does not.
        std::this_thread::sleep_for(100ms);
        EXPECT_EQ(probe.timeoutCalls(), 0);

        m_logical.onSimulatedTime(Duration{9ms});
        std::this_thread::sleep_for(20ms);
        EXPECT_EQ(probe.timeoutCalls(), 0);

        m_logical.onSimulatedTime(Duration{10ms});
        EXPECT_TRUE(waitFor([&probe] { return probe.timeoutCalls() == 1; }));
    }

    TEST_F(GazeboClockDriverTest, AcceleratedTheCallsFollowTheSimulatedTime)
    {
        LogicalProbe probe{m_time};
        probe.timeout().start(10s);
        probe.timer().start(1s);

        // Ten simulated seconds in a few real milliseconds, by steps of 1 ms as Gazebo publishes.
        constexpr int steps = 10'000;
        for (int step = 1; step <= steps; ++step)
        {
            m_logical.onSimulatedTime(Duration{std::chrono::milliseconds{step}});
        }

        EXPECT_TRUE(waitFor([&probe] { return probe.timeoutCalls() == 1; }));
        EXPECT_TRUE(waitFor([&probe] {
            return probe.timerCalls() + static_cast<int>(probe.timer().missedPeriods()) == 10;
        }));
    }

    TEST_F(GazeboClockDriverTest, ADeadlineAlreadyReachedIsCalledWithoutANewTime)
    {
        m_logical.onSimulatedTime(Duration{5s});
        LogicalProbe probe{m_time};

        probe.timeout().start(Duration::zero());

        EXPECT_TRUE(waitFor([&probe] { return probe.timeoutCalls() == 1; }));
    }

    TEST_F(GazeboClockDriverTest, TheLogicalClockStartsAtTheTimeOfGazebo)
    {
        // A drone started in a simulation that already runs: its countdowns are relative.
        m_logical.onSimulatedTime(Duration{1000s});
        LogicalProbe probe{m_time};
        probe.timeout().start(10ms);

        m_logical.onSimulatedTime(Duration{1000s} + Duration{9ms});
        std::this_thread::sleep_for(20ms);
        EXPECT_EQ(probe.timeoutCalls(), 0);

        m_logical.onSimulatedTime(Duration{1000s} + Duration{10ms});
        EXPECT_TRUE(waitFor([&probe] { return probe.timeoutCalls() == 1; }));
    }

    TEST_F(GazeboClockDriverTest, AFirstTimeOfZeroIsATime)
    {
        EXPECT_FALSE(m_logical.waitForFirstTime(std::chrono::milliseconds{10}));

        m_logical.onSimulatedTime(Duration::zero()); // Gazebo paused at its start

        EXPECT_TRUE(m_logical.waitForFirstTime(std::chrono::milliseconds{10}));
    }

} // namespace
} // namespace quadrille::sim
