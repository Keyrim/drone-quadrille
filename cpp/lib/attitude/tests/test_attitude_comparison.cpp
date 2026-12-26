#include "attitude_comparison.hpp"

#include "attitude/constants/filter_settings.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/utilities/rotations.hpp"

#include <gtest/gtest.h>

#include <act_os/clock.hpp>

#include <chrono>

namespace quadrille::attitude
{
namespace
{

    using Time = act::os::Clock::time_point;
    using std::chrono_literals::operator""ms;

    constexpr float TOLERANCE = 0.01F;      ///< In degrees
    constexpr float TILT_TOLERANCE = 0.05F; ///< In degrees: near 0, a tilt is less exact
    constexpr float EAST = 90.0F;           ///< The heading of the X axis of the room, in degrees

    // Headings 10 degrees on each side of the north.
    constexpr float LEFT_OF_NORTH = 350.0F;
    constexpr float RIGHT_OF_NORTH = 10.0F;

    /** @brief What a comparison that gave nothing is read as: no gap that a test expects */
    constexpr AttitudeGap NONE{.estimated = {}, .exact = {}, .tilt = -1.0F, .heading = 1000.0F};

    /** @brief An orientation from its heading, then its roll, in degrees */
    Quaternion orientationOf(float heading, float roll = 0.0F)
    {
        // The nose to the north is the X axis of the drone along the Y axis of the room: a quarter
        // of a turn. The heading is clockwise, a turn around Z is not.
        const Quaternion turn = fromRotation({.z = (EAST - heading) * RADIANS});
        return product(turn, fromRotation({.x = roll * RADIANS}));
    }

    TEST(AttitudeComparisonTest, TheSameOrientationHasNoGap)
    {
        AttitudeComparison comparison;
        EXPECT_FALSE(comparison.addExact(Time{1ms}, orientationOf(30.0F, 20.0F)).has_value());

        const AttitudeGap gap =
            comparison.addEstimated(Time{1ms}, orientationOf(30.0F, 20.0F)).value_or(NONE);

        EXPECT_NEAR(gap.tilt, 0.0F, TILT_TOLERANCE);
        EXPECT_NEAR(gap.heading, 0.0F, TOLERANCE);
        EXPECT_EQ(comparison.unmatched(), 0U);
    }

    TEST(AttitudeComparisonTest, ARollIsATiltAndNoHeading)
    {
        AttitudeComparison comparison;
        EXPECT_FALSE(comparison.addEstimated(Time{1ms}, orientationOf(70.0F, 10.0F)).has_value());

        const AttitudeGap gap = comparison.addExact(Time{1ms}, orientationOf(70.0F)).value_or(NONE);

        EXPECT_NEAR(gap.tilt, 10.0F, TOLERANCE);
        EXPECT_NEAR(gap.heading, 0.0F, TOLERANCE);
        EXPECT_FLOAT_EQ(gap.estimated.x, orientationOf(70.0F, 10.0F).x);
        EXPECT_FLOAT_EQ(gap.exact.x, orientationOf(70.0F).x);
    }

    TEST(AttitudeComparisonTest, TheHeadingGoesTheShortWayAcrossTheNorth)
    {
        AttitudeComparison comparison;
        static_cast<void>(comparison.addExact(Time{1ms}, orientationOf(RIGHT_OF_NORTH)));
        const AttitudeGap before =
            comparison.addEstimated(Time{1ms}, orientationOf(LEFT_OF_NORTH)).value_or(NONE);
        static_cast<void>(comparison.addExact(Time{2ms}, orientationOf(LEFT_OF_NORTH)));
        const AttitudeGap after =
            comparison.addEstimated(Time{2ms}, orientationOf(RIGHT_OF_NORTH)).value_or(NONE);

        EXPECT_NEAR(before.heading, -20.0F, TOLERANCE);
        EXPECT_NEAR(before.tilt, 0.0F, TILT_TOLERANCE);
        EXPECT_NEAR(after.heading, 20.0F, TOLERANCE);
    }

    TEST(AttitudeComparisonTest, NoseUpASmallGapIsASmallHeading)
    {
        // The two angles of heading say nothing there: a degree of tilt turns them by any angle.
        const Quaternion exact =
            product(orientationOf(30.0F), fromRotation({.y = -90.0F * RADIANS}));
        const Quaternion estimated = product(fromRotation({.x = 1.0F * RADIANS}), exact);

        const AttitudeGap gap = gapOf(estimated, exact);

        EXPECT_NEAR(gap.tilt, 1.0F, TILT_TOLERANCE);
        EXPECT_NEAR(gap.heading, 0.0F, TILT_TOLERANCE);
    }

    TEST(AttitudeComparisonTest, TwoTimesAreNotCompared)
    {
        AttitudeComparison comparison;
        EXPECT_FALSE(comparison.addEstimated(Time{1ms}, orientationOf(0.0F)).has_value());
        EXPECT_FALSE(comparison.addExact(Time{2ms}, orientationOf(0.0F)).has_value());
        EXPECT_FALSE(comparison.addEstimated(Time{3ms}, orientationOf(0.0F)).has_value());
        EXPECT_EQ(comparison.unmatched(), 0U);

        EXPECT_FALSE(comparison.addExact(Time{4ms}, orientationOf(0.0F)).has_value());

        EXPECT_EQ(comparison.unmatched(), 1U);
    }

    TEST(AttitudeComparisonTest, AnExactOneIsComparedOnce)
    {
        AttitudeComparison comparison;
        static_cast<void>(comparison.addExact(Time{1ms}, orientationOf(0.0F)));
        ASSERT_TRUE(comparison.addEstimated(Time{1ms}, orientationOf(0.0F)).has_value());

        EXPECT_FALSE(comparison.addEstimated(Time{1ms}, orientationOf(0.0F)).has_value());
        static_cast<void>(comparison.addExact(Time{2ms}, orientationOf(0.0F)));

        EXPECT_EQ(comparison.unmatched(), 0U);
    }

} // namespace
} // namespace quadrille::attitude
