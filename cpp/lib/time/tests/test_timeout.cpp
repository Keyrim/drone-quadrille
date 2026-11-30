#include "manual_clock_driver.hpp"

#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace quadrille::time
{
namespace
{

    using std::chrono_literals::operator""ms;

    /** @brief Owns a countdown, counts its calls, and runs an action in the call */
    class TimeoutProbe
    {
      public:
        explicit TimeoutProbe(TimeManager &time)
            : m_timeout(time.createTimeout<LogicalClock, &TimeoutProbe::onTimeout>(*this))
        {
        }

        Timeout &timeout()
        {
            return m_timeout;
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
        void onTimeout()
        {
            ++m_calls;
            if (m_action)
            {
                m_action();
            }
        }

        Timeout m_timeout;
        int m_calls{0};
        std::function<void()> m_action;
    };

    class TimeoutTest : public ::testing::Test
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

    TEST_F(TimeoutTest, IsStoppedWhenMade)
    {
        TimeoutProbe probe{m_time};

        EXPECT_FALSE(probe.timeout().isRunning());
        m_logical.advance(1000ms);
        EXPECT_EQ(probe.calls(), 0);
    }

    TEST_F(TimeoutTest, CallsOnceAtItsDeadline)
    {
        TimeoutProbe probe{m_time};

        probe.timeout().start(200ms);
        EXPECT_TRUE(probe.timeout().isRunning());

        m_logical.advance(199ms);
        EXPECT_EQ(probe.calls(), 0);

        m_logical.advance(1ms);
        EXPECT_EQ(probe.calls(), 1);
        EXPECT_FALSE(probe.timeout().isRunning());

        m_logical.advance(1000ms);
        EXPECT_EQ(probe.calls(), 1);
    }

    TEST_F(TimeoutTest, StartAgainRestartsTheCountdown)
    {
        TimeoutProbe probe{m_time};

        probe.timeout().start(200ms);
        constexpr int restarts = 10;
        for (int i = 0; i < restarts; ++i)
        {
            m_logical.advance(150ms);
            probe.timeout().start(200ms);
        }
        EXPECT_EQ(probe.calls(), 0);

        m_logical.advance(200ms);
        EXPECT_EQ(probe.calls(), 1);
    }

    TEST_F(TimeoutTest, StopCancels)
    {
        TimeoutProbe probe{m_time};

        probe.timeout().start(200ms);
        m_logical.advance(100ms);
        probe.timeout().stop();

        EXPECT_FALSE(probe.timeout().isRunning());
        m_logical.advance(1000ms);
        EXPECT_EQ(probe.calls(), 0);
    }

    TEST_F(TimeoutTest, StopWhenStoppedDoesNothing)
    {
        TimeoutProbe probe{m_time};

        probe.timeout().stop();
        probe.timeout().start(200ms);
        probe.timeout().stop();
        probe.timeout().stop();

        m_logical.advance(1000ms);
        EXPECT_EQ(probe.calls(), 0);
    }

    TEST_F(TimeoutTest, StartInItsOwnCallArmsItAgain)
    {
        TimeoutProbe probe{m_time};
        probe.setAction([&probe] { probe.timeout().start(100ms); });

        probe.timeout().start(100ms);
        m_logical.advance(100ms);
        EXPECT_EQ(probe.calls(), 1);
        EXPECT_TRUE(probe.timeout().isRunning());

        m_logical.advance(99ms);
        EXPECT_EQ(probe.calls(), 1);
        m_logical.advance(1ms);
        EXPECT_EQ(probe.calls(), 2);
    }

    TEST_F(TimeoutTest, StopInItsOwnCallDoesNothing)
    {
        TimeoutProbe probe{m_time};
        probe.setAction([&probe] { probe.timeout().stop(); });

        probe.timeout().start(100ms);
        m_logical.advance(100ms);

        EXPECT_EQ(probe.calls(), 1);
        EXPECT_FALSE(probe.timeout().isRunning());
        m_logical.advance(1000ms);
        EXPECT_EQ(probe.calls(), 1);
    }

    TEST_F(TimeoutTest, StopInACallCancelsAnotherDueAtTheSameTime)
    {
        TimeoutProbe first{m_time};
        TimeoutProbe second{m_time};
        first.setAction([&second] { second.timeout().stop(); });

        first.timeout().start(100ms);
        second.timeout().start(100ms);
        m_logical.advance(100ms);

        EXPECT_EQ(first.calls(), 1);
        EXPECT_EQ(second.calls(), 0);
        EXPECT_FALSE(second.timeout().isRunning());
    }

    TEST_F(TimeoutTest, StartInACallArmsAnother)
    {
        TimeoutProbe first{m_time};
        TimeoutProbe second{m_time};
        first.setAction([&second] { second.timeout().start(50ms); });

        first.timeout().start(100ms);
        m_logical.advance(100ms);
        EXPECT_EQ(second.calls(), 0);
        EXPECT_TRUE(second.timeout().isRunning());

        m_logical.advance(50ms);
        EXPECT_EQ(second.calls(), 1);
    }

    TEST_F(TimeoutTest, StartInACallPostponesAnotherDueAtTheSameTime)
    {
        TimeoutProbe first{m_time};
        TimeoutProbe second{m_time};
        first.setAction([&second] { second.timeout().start(50ms); });

        first.timeout().start(100ms);
        second.timeout().start(100ms);
        m_logical.advance(100ms);
        EXPECT_EQ(second.calls(), 0);

        m_logical.advance(50ms);
        EXPECT_EQ(second.calls(), 1);
    }

    TEST_F(TimeoutTest, CallsInTheOrderOfTheDeadlines)
    {
        std::vector<int> order;
        TimeoutProbe late{m_time};
        TimeoutProbe early{m_time};
        TimeoutProbe sameAsLateArmedAfter{m_time};
        late.setAction([&order] { order.push_back(2); });
        early.setAction([&order] { order.push_back(1); });
        sameAsLateArmedAfter.setAction([&order] { order.push_back(3); });

        late.timeout().start(200ms);
        early.timeout().start(100ms);
        sameAsLateArmedAfter.timeout().start(200ms);
        m_logical.advance(500ms);

        EXPECT_EQ(order, (std::vector<int>{1, 2, 3}));
    }

    TEST_F(TimeoutTest, DestroyedWhileRunningIsCancelled)
    {
        TimeoutProbe kept{m_time};
        auto destroyed = std::make_unique<TimeoutProbe>(m_time);

        destroyed->timeout().start(100ms);
        kept.timeout().start(200ms);
        destroyed.reset();

        m_logical.advance(200ms);
        EXPECT_EQ(kept.calls(), 1);
        EXPECT_EQ(m_logical.deadline(), std::nullopt);
    }

    TEST_F(TimeoutTest, OnlyItsOwnClockMovesIt)
    {
        TimeoutProbe probe{m_time};

        probe.timeout().start(100ms);
        m_system.advance(1000ms);
        EXPECT_EQ(probe.calls(), 0);

        m_logical.advance(100ms);
        EXPECT_EQ(probe.calls(), 1);
    }

    TEST_F(TimeoutTest, AHugeDelayIsNeverReachedAndKeepsTheOthers)
    {
        TimeoutProbe huge{m_time};
        TimeoutProbe normal{m_time};
        m_logical.advance(1000ms);

        huge.timeout().start(Duration::max()); // past the end of the clock: kept at its end
        normal.timeout().start(100ms);
        m_logical.advance(100ms);

        EXPECT_EQ(normal.calls(), 1);
        EXPECT_EQ(huge.calls(), 0);
        EXPECT_TRUE(huge.timeout().isRunning());
    }

    TEST(TimeManagerLifetimeTest, TheDriversAreStoppedWithTheTimeManager)
    {
        ManualClockDriver system;
        ManualClockDriver logical;
        {
            TimeManager time{system, logical};
            ASSERT_TRUE(time.init());
            EXPECT_TRUE(system.isStarted());
            EXPECT_TRUE(logical.isStarted());
        }
        EXPECT_FALSE(system.isStarted());
        EXPECT_FALSE(logical.isStarted());
    }

} // namespace
} // namespace quadrille::time
