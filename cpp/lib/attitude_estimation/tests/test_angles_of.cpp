#include "attitude_estimation/models/angles.hpp"
#include "attitude_estimation/models/quaternion.hpp"
#include "attitude_estimation/utilities/angles_of.hpp"
#include "attitude_estimation/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace quadrille::attitude_estimation
{
namespace
{

    constexpr float NEAR = 0.01F;
    constexpr float RADIANS = std::numbers::pi_v<float> / 180.0F;

    /** @brief The angles once turned, in the axes of the drone, from the nose to the north, level;
     *         the turn in degrees */
    Angles turnedBy(const imu::Vector3 &degrees)
    {
        const Quaternion north = fromRotation({.x = 0.0F, .y = 0.0F, .z = 90.0F * RADIANS});
        return anglesOf(product(
            north,
            fromRotation(
                {.x = degrees.x * RADIANS, .y = degrees.y * RADIANS, .z = degrees.z * RADIANS})));
    }

    void expectNear(const Angles &actual, const Angles &expected)
    {
        EXPECT_NEAR(actual.roll, expected.roll, NEAR);
        EXPECT_NEAR(actual.pitch, expected.pitch, NEAR);
        // Just under 360 is as near to 0 as just over it.
        EXPECT_NEAR(std::remainder(actual.heading - expected.heading, 360.0F), 0.0F, NEAR);
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the angles are
    // the cases themselves, each read where it is used

    TEST(AnglesOfTest, TheNoseToTheNorth)
    {
        expectNear(turnedBy({}), {.roll = 0.0F, .pitch = 0.0F, .heading = 0.0F});
    }

    TEST(AnglesOfTest, TheIdentityIsTheNoseToTheEast)
    {
        expectNear(anglesOf(Quaternion{}), {.roll = 0.0F, .pitch = 0.0F, .heading = 90.0F});
    }

    TEST(AnglesOfTest, TheRightSideDown)
    {
        // Y is to the left: a turn around X, forward, takes the left side up.
        expectNear(turnedBy({.x = 30.0F, .y = 0.0F, .z = 0.0F}),
                   {.roll = 30.0F, .pitch = 0.0F, .heading = 0.0F});
    }

    TEST(AnglesOfTest, TheNoseUp)
    {
        expectNear(turnedBy({.x = 0.0F, .y = -30.0F, .z = 0.0F}),
                   {.roll = 0.0F, .pitch = 30.0F, .heading = 0.0F});
    }

    TEST(AnglesOfTest, TurnedToTheRightAndToTheLeft)
    {
        expectNear(turnedBy({.x = 0.0F, .y = 0.0F, .z = -90.0F}),
                   {.roll = 0.0F, .pitch = 0.0F, .heading = 90.0F});
        expectNear(turnedBy({.x = 0.0F, .y = 0.0F, .z = 90.0F}),
                   {.roll = 0.0F, .pitch = 0.0F, .heading = 270.0F});
    }

    TEST(AnglesOfTest, OnItsBack)
    {
        const Angles angles = turnedBy({.x = 180.0F, .y = 0.0F, .z = 0.0F});

        EXPECT_NEAR(std::fabs(angles.roll), 180.0F, NEAR);
        expectNear(angles, {.roll = angles.roll, .pitch = 0.0F, .heading = 0.0F});
    }

    TEST(AnglesOfTest, AHairToTheLeftOfTheNorth)
    {
        for (const float degrees : {1e-7F, 1e-6F, 1e-5F, 1e-4F})
        {
            const float heading = turnedBy({.x = 0.0F, .y = 0.0F, .z = degrees}).heading;

            EXPECT_GE(heading, 0.0F);
            EXPECT_LT(heading, 360.0F);
            EXPECT_NEAR(std::remainder(heading, 360.0F), 0.0F, NEAR);
        }
    }

    TEST(AnglesOfTest, TheNoseStraightUpOrDown)
    {
        // At many headings: at some, the rounding takes the nose past the vertical.
        for (const float up : {90.0F, -90.0F})
        {
            const Quaternion nose = fromRotation({.x = 0.0F, .y = -up * RADIANS, .z = 0.0F});
            for (int k = 0; k < 3600; ++k)
            {
                const float yaw = 0.1F * static_cast<float>(k) * RADIANS;
                const Angles angles =
                    anglesOf(product(fromRotation({.x = 0.0F, .y = 0.0F, .z = yaw}), nose));

                ASSERT_NEAR(angles.pitch, up, 0.1F) << k;
                ASSERT_TRUE(std::isfinite(angles.roll) && std::isfinite(angles.heading)) << k;
            }
        }
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude_estimation
