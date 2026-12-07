#include "manual_clock_driver.hpp"

#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

namespace quadrille::time
{
namespace
{

    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;

    class TimeManagerTest : public ::testing::Test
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

    TEST_F(TimeManagerTest, EachClockGivesTheTimeOfItsDriver)
    {
        m_system.advance(300ms);
        m_logical.advance(100ms);

        EXPECT_EQ(m_time.now<SystemClock>().time_since_epoch(), Duration{300ms});
        EXPECT_EQ(m_time.now<LogicalClock>().time_since_epoch(), Duration{100ms});
    }

    TEST_F(TimeManagerTest, DisplayTimeIsTheSystemTimeWhileTheOffsetIsNotKnown)
    {
        m_system.advance(12s);
        const TimePoint<SystemClock> now = m_time.now<SystemClock>();

        EXPECT_EQ(m_time.toDisplayTime(now).time_since_epoch(), Duration{12s});
    }

    TEST_F(TimeManagerTest, DisplayTimeAddsTheOffset)
    {
        constexpr Duration offset{1'764'400'000s};
        m_system.advance(12s);
        m_time.setDisplayOffset(offset);

        EXPECT_EQ(m_time.toDisplayTime(m_time.now<SystemClock>()).time_since_epoch(),
                  offset + Duration{12s});
    }

    TEST_F(TimeManagerTest, DisplayOffsetAppliesToTheTimesAlreadyTaken)
    {
        constexpr Duration offset{1'764'400'000s};
        m_system.advance(5s);
        const TimePoint<SystemClock> before = m_time.now<SystemClock>();
        m_system.advance(10s);

        m_time.setDisplayOffset(offset);

        EXPECT_EQ(m_time.toDisplayTime(before).time_since_epoch(), offset + Duration{5s});
    }

    TEST_F(TimeManagerTest, DisplayOffsetIsNoneUntilSet)
    {
        constexpr Duration offset{1'764'400'000s};
        EXPECT_FALSE(m_time.displayOffset().has_value());

        m_time.setDisplayOffset(offset);

        EXPECT_EQ(m_time.displayOffset(), offset);
    }

    TEST_F(TimeManagerTest, TheDisplayOffsetIsSetOnce)
    {
        constexpr Duration first{1'764'400'000s};
        constexpr Duration second{42s};
        m_system.advance(12s);

        m_time.setDisplayOffset(first);
        m_time.setDisplayOffset(second);

        EXPECT_EQ(m_time.toDisplayTime(m_time.now<SystemClock>()).time_since_epoch(),
                  first + Duration{12s});
    }

} // namespace
} // namespace quadrille::time
