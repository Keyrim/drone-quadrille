#include "manual_clock_driver.hpp"

#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <atomic>

namespace quadrille::time
{
namespace
{

    using std::chrono_literals::operator""ms;

    /** @brief Owns a countdown whose call posts an event, as the countdown of a manager does */
    class PostingOwner
    {
      public:
        explicit PostingOwner(TimeManager &time)
            : countdown(time.createTimeout<LogicalClock, &PostingOwner::post>(*this))
        {
        }

        Timeout countdown;            ///< The countdown
        std::atomic<bool> due{false}; ///< The event it posts

      private:
        void post()
        {
            due.store(true);
        }
    };

    class TakeCountdownTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
        }

        ManualClockDriver m_system;
        ManualClockDriver m_logical;
        TimeManager m_time{m_system, m_logical};
        PostingOwner m_owner{m_time};
    };

    TEST_F(TakeCountdownTest, NothingPostedIsNotTaken)
    {
        EXPECT_FALSE(takeCountdown(m_owner.due, m_owner.countdown));
        EXPECT_FALSE(m_owner.due.load());
    }

    TEST_F(TakeCountdownTest, AnEventPostedWhileTheCountdownRunsAgainIsIgnoredAndCleared)
    {
        m_owner.countdown.start(100ms);
        m_logical.advance(100ms);
        ASSERT_TRUE(m_owner.due.load());
        // Started again before the event is taken: the event is from a start before.
        m_owner.countdown.start(100ms);

        EXPECT_FALSE(takeCountdown(m_owner.due, m_owner.countdown));
        EXPECT_FALSE(m_owner.due.load());
    }

    TEST_F(TakeCountdownTest, AnEventPostedWithTheCountdownNotRunningIsTakenAndCleared)
    {
        m_owner.countdown.start(100ms);
        m_logical.advance(100ms);
        ASSERT_TRUE(m_owner.due.load());

        EXPECT_TRUE(takeCountdown(m_owner.due, m_owner.countdown));
        EXPECT_FALSE(m_owner.due.load());
    }

} // namespace
} // namespace quadrille::time
