#include "manual_clock_driver.hpp"

#include "time/services/time_manager.hpp"
#include "time/services/timer.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <functional>
#include <utility>

namespace quadrille::time
{
namespace
{

    using std::chrono_literals::operator""ms;

    /** @brief Owns a periodic call, counts its calls, and runs an action in the call */
    class TimerProbe
    {
      public:
        explicit TimerProbe(TimeManager &time)
            : m_timer(time.createTimer<SystemClock, &TimerProbe::onPeriod>(*this))
        {
        }

        Timer &timer()
        {
            return m_timer;
        }

        [[nodiscard]] int calls() const
        {
            return m_calls;
        }

        void setAction(std::function<void()> action)
        {
            m_action = std::move(action);
        }

      private:
        void onPeriod()
        {
            ++m_calls;
            if (m_action)
            {
                m_action();
            }
        }

        Timer m_timer;
        int m_calls{0};
        std::function<void()> m_action;
    };

    class TimerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
        }

        ManualClockDriver m_system;
        ManualClockDriver m_logical;
        TimeManager m_time{m_system, m_logical};
    };

    TEST_F(TimerTest, CallsAtEachPeriod)
    {
        TimerProbe probe{m_time};

        probe.timer().start(100ms);
        m_system.advance(99ms);
        EXPECT_EQ(probe.calls(), 0);

        constexpr int periods = 5;
        for (int i = 1; i <= periods; ++i)
        {
            m_system.advance(i == 1 ? 1ms : 100ms);
            EXPECT_EQ(probe.calls(), i);
        }
        EXPECT_TRUE(probe.timer().isRunning());
        EXPECT_EQ(probe.timer().missedPeriods(), 0U);
    }

    TEST_F(TimerTest, DoesNotDriftWhenCalledLate)
    {
        TimerProbe probe{m_time};

        probe.timer().start(100ms);
        m_system.advance(130ms); // called 30 ms late: the next deadline stays at 200 ms
        EXPECT_EQ(probe.calls(), 1);

        m_system.advance(69ms);
        EXPECT_EQ(probe.calls(), 1);
        m_system.advance(1ms);
        EXPECT_EQ(probe.calls(), 2);
    }

    TEST_F(TimerTest, SkipsAndCountsTheMissedPeriods)
    {
        TimerProbe probe{m_time};

        probe.timer().start(100ms);
        m_system.advance(350ms); // deadlines 100, 200 and 300 reached: one call, two missed

        EXPECT_EQ(probe.calls(), 1);
        EXPECT_EQ(probe.timer().missedPeriods(), 2U);

        m_system.advance(50ms); // back on the grid, at 400 ms
        EXPECT_EQ(probe.calls(), 2);
        EXPECT_EQ(probe.timer().missedPeriods(), 2U);
    }

    TEST_F(TimerTest, StartAgainResetsTheMissedPeriods)
    {
        TimerProbe probe{m_time};

        probe.timer().start(100ms);
        m_system.advance(350ms);
        ASSERT_EQ(probe.timer().missedPeriods(), 2U);

        probe.timer().start(100ms);
        EXPECT_EQ(probe.timer().missedPeriods(), 0U);
    }

    TEST_F(TimerTest, StopCancels)
    {
        TimerProbe probe{m_time};

        probe.timer().start(100ms);
        m_system.advance(250ms);
        ASSERT_EQ(probe.calls(), 1);
        probe.timer().stop();

        EXPECT_FALSE(probe.timer().isRunning());
        m_system.advance(1000ms);
        EXPECT_EQ(probe.calls(), 1);
    }

    TEST_F(TimerTest, StopInItsOwnCallCancels)
    {
        TimerProbe probe{m_time};
        probe.setAction([&probe] {
            if (probe.calls() == 3)
            {
                probe.timer().stop();
            }
        });

        probe.timer().start(100ms);
        constexpr int periods = 10;
        for (int i = 0; i < periods; ++i)
        {
            m_system.advance(100ms);
        }

        EXPECT_EQ(probe.calls(), 3);
        EXPECT_FALSE(probe.timer().isRunning());
    }

    TEST_F(TimerTest, StartInItsOwnCallTakesTheNewPeriod)
    {
        TimerProbe probe{m_time};
        probe.setAction([&probe] {
            if (probe.calls() == 1)
            {
                probe.timer().start(50ms);
            }
        });

        probe.timer().start(100ms);
        m_system.advance(100ms);
        ASSERT_EQ(probe.calls(), 1);

        m_system.advance(50ms);
        EXPECT_EQ(probe.calls(), 2);
        m_system.advance(50ms);
        EXPECT_EQ(probe.calls(), 3);
    }

    TEST_F(TimerTest, StopInACallCancelsAnotherDueAtTheSameTime)
    {
        TimerProbe first{m_time};
        TimerProbe second{m_time};
        first.setAction([&second] { second.timer().stop(); });

        first.timer().start(100ms);
        second.timer().start(100ms);
        m_system.advance(100ms);

        EXPECT_EQ(first.calls(), 1);
        EXPECT_EQ(second.calls(), 0);
        EXPECT_FALSE(second.timer().isRunning());
    }

    TEST_F(TimerTest, StartInACallArmsAnother)
    {
        TimerProbe first{m_time};
        TimerProbe second{m_time};
        first.setAction([&first, &second] {
            second.timer().start(30ms);
            first.timer().stop();
        });

        first.timer().start(100ms);
        m_system.advance(100ms);
        EXPECT_EQ(second.calls(), 0);

        m_system.advance(30ms);
        EXPECT_EQ(second.calls(), 1);
        m_system.advance(30ms);
        EXPECT_EQ(second.calls(), 2);
        EXPECT_EQ(first.calls(), 1);
    }

    TEST_F(TimerTest, APeriodOfZeroOrLessLeavesItStopped)
    {
        TimerProbe probe{m_time};

        probe.timer().start(100ms);
        probe.timer().start(Duration::zero());
        EXPECT_FALSE(probe.timer().isRunning());

        probe.timer().start(-Duration{100ms});
        EXPECT_FALSE(probe.timer().isRunning());

        m_system.advance(1000ms);
        EXPECT_EQ(probe.calls(), 0);
    }

    TEST_F(TimerTest, APeriodThatWouldPassTheEndOfTheClockStopsTheCalls)
    {
        TimerProbe probe{m_time};

        probe.timer().start(Duration::max() / 2);
        m_system.advance(Duration::max() / 2);
        EXPECT_EQ(probe.calls(), 1);

        // The next deadline would be past the end of the clock: kept at its end, never reached.
        m_system.advance(Duration::max() / 4);
        EXPECT_EQ(probe.calls(), 1);
        EXPECT_TRUE(probe.timer().isRunning());
    }

} // namespace
} // namespace quadrille::time
