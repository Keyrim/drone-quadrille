#include "time/services/time_manager.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <chrono>

namespace quadrille::time
{
namespace
{

    using act::os::Clock;
    using std::chrono_literals::operator""s;

    class TimeManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
        }

        TimeManager m_time;
    };

    TEST_F(TimeManagerTest, DisplayTimeIsTheSystemTimeWhileTheOffsetIsNotKnown)
    {
        const Clock::time_point now{12s};

        EXPECT_EQ(m_time.toDisplayTime(now).time_since_epoch(), Clock::duration{12s});
    }

    TEST_F(TimeManagerTest, DisplayTimeAddsTheOffset)
    {
        constexpr Clock::duration offset{1'764'400'000s};
        const Clock::time_point now{12s};
        m_time.setDisplayOffset(offset);

        EXPECT_EQ(m_time.toDisplayTime(now).time_since_epoch(), offset + Clock::duration{12s});
    }

    TEST_F(TimeManagerTest, DisplayOffsetAppliesToTheTimesAlreadyTaken)
    {
        constexpr Clock::duration offset{1'764'400'000s};
        const Clock::time_point before{5s};

        m_time.setDisplayOffset(offset);

        EXPECT_EQ(m_time.toDisplayTime(before).time_since_epoch(), offset + Clock::duration{5s});
    }

    TEST_F(TimeManagerTest, DisplayOffsetIsNoneUntilSet)
    {
        constexpr Clock::duration offset{1'764'400'000s};
        EXPECT_FALSE(m_time.displayOffset().has_value());

        m_time.setDisplayOffset(offset);

        EXPECT_EQ(m_time.displayOffset(), offset);
    }

    TEST_F(TimeManagerTest, TheDisplayOffsetIsSetOnce)
    {
        constexpr Clock::duration first{1'764'400'000s};
        constexpr Clock::duration second{42s};
        const Clock::time_point now{12s};

        m_time.setDisplayOffset(first);
        m_time.setDisplayOffset(second);

        EXPECT_EQ(m_time.toDisplayTime(now).time_since_epoch(), first + Clock::duration{12s});
    }

} // namespace
} // namespace quadrille::time
