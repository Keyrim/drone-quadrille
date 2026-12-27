#include "attitude/models/angles.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/services/tracked_orientation.hpp"
#include "attitude/types/field_result.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>

namespace quadrille::attitude
{
namespace
{

    using imu::Vector3;

    constexpr float DEG = std::numbers::pi_v<float> / 180.0F;

    /** @brief What a level drone at rest, its nose to the east, measures: up, and the north on its
     *         left */
    constexpr Vector3 LEVEL{.x = 0.0F, .y = 0.0F, .z = 9.81F};
    constexpr Vector3 FIELD{.x = 0.0F, .y = 21.0F, .z = -43.0F};

    /** @brief Whether an orientation is made of numbers */
    bool isFinite(const Quaternion &orientation)
    {
        return std::isfinite(orientation.w) && std::isfinite(orientation.x) &&
               std::isfinite(orientation.y) && std::isfinite(orientation.z);
    }

    /** @brief The heading of an orientation, in degrees */
    float headingOf(const TrackedOrientation &tracked)
    {
        return anglesOf(tracked.orientation()).heading;
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the angles,
    // the fields and the limits are the cases themselves, each read where it is used

    TEST(TrackedOrientationTest, StartsWithoutAFieldTheNoseUpOrDown)
    {
        // Exactly: the nose then has no horizontal part at all to take to the north.
        for (const float nose : {1.0F, -1.0F})
        {
            TrackedOrientation tracked;

            tracked.start({.x = nose * 9.81F, .y = 0.0F, .z = 0.0F}, std::nullopt);

            const Vector3 up = rotate(tracked.orientation(), {.x = nose, .y = 0.0F, .z = 0.0F});
            EXPECT_NEAR(up.z, 1.0F, 1e-5F);
            EXPECT_FALSE(tracked.hasNorth());
        }
    }

    TEST(TrackedOrientationTest, StartsWithoutAFieldAtAHeadingOfZero)
    {
        // The nose up, then down, to 3 degrees from the vertical.
        for (const float pitch : {0.0F, 45.0F, 80.0F, 87.0F, -45.0F, -80.0F, -87.0F})
        {
            TrackedOrientation tracked;
            const float angle = pitch * DEG;

            const FieldResult result = tracked.start(
                {.x = 9.81F * std::sin(angle), .y = 0.0F, .z = 9.81F * std::cos(angle)},
                std::nullopt);

            EXPECT_EQ(result, FieldResult::NONE);
            const Angles angles = anglesOf(tracked.orientation());
            EXPECT_NEAR(angles.pitch, pitch, 0.1F);
            EXPECT_NEAR(std::remainder(angles.heading, 360.0F), 0.0F, 0.1F) << pitch;
        }
    }

    TEST(TrackedOrientationTest, AStartJudgesItsField)
    {
        constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();
        const std::array<std::pair<Vector3, FieldResult>, 5> fields{
            {{{.x = 0.0F, .y = 21.0F, .z = -43.0F}, FieldResult::OK},
             {{.x = 0.0F, .y = 100.0F, .z = 0.0F}, FieldResult::NORM_OUT_OF_RANGE},
             {{.x = 0.0F, .y = NOT_A_NUMBER, .z = -43.0F}, FieldResult::NORM_OUT_OF_RANGE},
             {{.x = 0.0F, .y = 0.0F, .z = -45.0F}, FieldResult::TOO_VERTICAL},
             {{.x = 0.0F, .y = 9.0F, .z = -45.0F}, FieldResult::TOO_VERTICAL}}};
        for (const auto &[field, expected] : fields)
        {
            TrackedOrientation tracked;

            EXPECT_EQ(tracked.start(LEVEL, field), expected);

            EXPECT_EQ(tracked.hasNorth(), expected == FieldResult::OK);
            EXPECT_TRUE(isFinite(tracked.orientation()));
        }
    }

    TEST(TrackedOrientationTest, AFieldAfterRefusedOnesTurnsNoFaster)
    {
        TrackedOrientation tracked;
        tracked.start(LEVEL, FIELD);
        const float before = headingOf(tracked);
        for (int k = 1; k <= 140; ++k)
        {
            tracked.turn({}, 0.001F);
            if (k % 14 == 0 && k < 140)
            {
                ASSERT_NE(tracked.takeField({.x = 100.0F, .y = 0.0F, .z = 0.0F}), FieldResult::OK);
            }
        }

        // The north 90 degrees away: 14 ms of correction, 0.6 degrees, and not 100 ms.
        ASSERT_EQ(tracked.takeField({.x = 21.0F, .y = 0.0F, .z = -43.0F}), FieldResult::OK);

        const float moved = std::fabs(std::remainder(headingOf(tracked) - before, 360.0F));
        EXPECT_GT(moved, 0.3F);
        EXPECT_LT(moved, 1.0F);
    }

    TEST(TrackedOrientationTest, AFieldOutOfRangeIsRefused)
    {
        TrackedOrientation tracked;
        tracked.start(LEVEL, FIELD);
        const Quaternion before = tracked.orientation();

        // 24 uT, 66 uT, then 45 uT within 10 degrees of the vertical; each to the east.
        EXPECT_EQ(tracked.takeField({.x = 12.0F, .y = 0.0F, .z = -20.78F}),
                  FieldResult::NORM_OUT_OF_RANGE);
        EXPECT_EQ(tracked.takeField({.x = 30.0F, .y = 0.0F, .z = -58.79F}),
                  FieldResult::NORM_OUT_OF_RANGE);
        EXPECT_EQ(tracked.takeField({.x = 7.0F, .y = 0.0F, .z = -44.45F}),
                  FieldResult::TOO_VERTICAL);
        EXPECT_EQ(tracked.takeField(
                      {.x = 30.0F, .y = std::numeric_limits<float>::quiet_NaN(), .z = 0.0F}),
                  FieldResult::NORM_OUT_OF_RANGE);

        const Quaternion after = tracked.orientation();
        EXPECT_EQ(after.w, before.w);
        EXPECT_EQ(after.x, before.x);
        EXPECT_EQ(after.y, before.y);
        EXPECT_EQ(after.z, before.z);
    }

    TEST(TrackedOrientationTest, TurnsInTheAxesOfTheDrone)
    {
        TrackedOrientation tracked;
        ASSERT_EQ(tracked.start(LEVEL, FIELD), FieldResult::OK);

        // The right side down by 90 degrees, then the nose, which turns in the plane of the room.
        tracked.turn({.x = 90.0F * DEG, .y = 0.0F, .z = 0.0F}, 0.1F);
        const Vector3 onItsSide = tracked.up();
        tracked.turn({.x = 0.0F, .y = 30.0F * DEG, .z = 0.0F}, 0.1F);
        const Vector3 turned = tracked.up();

        EXPECT_NEAR(onItsSide.y, 1.0F, 1e-5F);
        EXPECT_NEAR(turned.y, 1.0F, 1e-5F);
        EXPECT_NEAR(turned.x, 0.0F, 1e-5F);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
