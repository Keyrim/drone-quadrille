#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/services/timer.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

namespace quadrille::time
{
namespace
{

    using std::chrono_literals::operator""ms;

    /** @brief Owns a countdown and a periodic call, and counts their calls from the thread */
    class ThreadedProbe
    {
      public:
        explicit ThreadedProbe(TimeManager &time)
            : m_timeout(time.createTimeout<SystemClock, &ThreadedProbe::onTimeout>(*this)),
              m_timer(time.createTimer<LogicalClock, &ThreadedProbe::onPeriod>(*this))
        {
        }

        Timeout &timeout()
        {
            return m_timeout;
        }

        Timer &timer()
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

        Timeout m_timeout;
        Timer m_timer;
        std::atomic<int> m_timeoutCalls{0};
        std::atomic<int> m_timerCalls{0};
    };

    class SteadyClockDriverTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
        }

        SteadyClockDriver m_system;
        SteadyClockDriver m_logical;
        TimeManager m_time{m_system, m_logical};
    };

    TEST_F(SteadyClockDriverTest, TimeStartsAtZeroAndMoves)
    {
        const auto first = m_time.now<SystemClock>().time_since_epoch();
        std::this_thread::sleep_for(10ms);
        const auto second = m_time.now<SystemClock>().time_since_epoch();

        EXPECT_LT(first, Duration{1000ms});
        EXPECT_GE(second - first, Duration{10ms});
    }

    TEST_F(SteadyClockDriverTest, TimeoutCallsFromTheThread)
    {
        ThreadedProbe probe{m_time};

        probe.timeout().start(20ms);
        std::this_thread::sleep_for(100ms);

        EXPECT_EQ(probe.timeoutCalls(), 1);
    }

    TEST_F(SteadyClockDriverTest, StopFromAnotherThreadCancels)
    {
        ThreadedProbe probe{m_time};

        probe.timeout().start(50ms);
        probe.timeout().stop();
        std::this_thread::sleep_for(100ms);

        EXPECT_EQ(probe.timeoutCalls(), 0);
    }

    TEST_F(SteadyClockDriverTest, TimerCallsAtEachPeriod)
    {
        ThreadedProbe probe{m_time};

        probe.timer().start(10ms);
        std::this_thread::sleep_for(105ms);
        probe.timer().stop();

        // Wide bounds: the test runs on a shared machine.
        const int calls = probe.timerCalls() + static_cast<int>(probe.timer().missedPeriods());
        EXPECT_GE(calls, 8);
        EXPECT_LE(calls, 11);
    }

    TEST_F(SteadyClockDriverTest, DisplayOffsetFromOsGivesTheTimeOfUnix)
    {
        m_time.setDisplayOffset(m_system.displayOffsetFromOs());

        const auto shown = m_time.toDisplayTime(m_time.now<SystemClock>());
        const auto unixNow = std::chrono::system_clock::now();

        EXPECT_LT(std::chrono::abs(unixNow - shown), Duration{100ms});
    }

    /** @brief Owns a countdown that starts itself again from its call, a few times */
    class RestartingProbe
    {
      public:
        explicit RestartingProbe(TimeManager &time)
            : m_timeout(time.createTimeout<SystemClock, &RestartingProbe::onTimeout>(*this))
        {
        }

        void start()
        {
            m_timeout.start(5ms);
        }

        [[nodiscard]] int calls() const
        {
            return m_calls.load();
        }

      private:
        void onTimeout()
        {
            if (++m_calls < RESTARTS)
            {
                m_timeout.start(5ms); // with the real lock: deadlocks if the call held it
            }
        }

        static constexpr int RESTARTS = 3;

        Timeout m_timeout;
        std::atomic<int> m_calls{0};
    };

    TEST_F(SteadyClockDriverTest, ACallStartsItsOwnTimeoutAgain)
    {
        RestartingProbe probe{m_time};

        probe.start();
        std::this_thread::sleep_for(100ms);

        EXPECT_EQ(probe.calls(), 3);
    }

} // namespace
} // namespace quadrille::time
