#include "attitude/models/angles.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <numbers>

namespace quadrille::attitude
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

    /** @brief The tilt once turned around an axis of the drone, from level with a heading; both in
     *         degrees */
    float tiltOnceTurned(const imu::Vector3 &degrees, float heading)
    {
        const Quaternion level = fromRotation({.x = 0.0F, .y = 0.0F, .z = heading * RADIANS});
        return tiltOf(product(
            level,
            fromRotation(
                {.x = degrees.x * RADIANS, .y = degrees.y * RADIANS, .z = degrees.z * RADIANS})));
    }

    /** @brief A turn from level, and the tilt it gives, in degrees */
    struct TiltCase
    {
        imu::Vector3 turn; ///< The turn, around an axis of the drone
        float tilt{0.0F};  ///< The tilt expected
    };

    TEST(TiltOfTest, IsTheAngleFromUpWhateverTheHeading)
    {
        constexpr std::array<TiltCase, 7> CASES{
            {{.turn = {}, .tilt = 0.0F},
             {.turn = {.x = 30.0F, .y = 0.0F, .z = 0.0F}, .tilt = 30.0F},
             {.turn = {.x = -30.0F, .y = 0.0F, .z = 0.0F}, .tilt = 30.0F},
             {.turn = {.x = 0.0F, .y = 30.0F, .z = 0.0F}, .tilt = 30.0F},
             {.turn = {.x = 0.0F, .y = -30.0F, .z = 0.0F}, .tilt = 30.0F},
             {.turn = {.x = 180.0F, .y = 0.0F, .z = 0.0F}, .tilt = 180.0F},
             {.turn = {.x = 0.0F, .y = 180.0F, .z = 0.0F}, .tilt = 180.0F}}};
        for (int heading = 0; heading < 360; ++heading)
        {
            for (const TiltCase &tried : CASES)
            {
                EXPECT_NEAR(tiltOnceTurned(tried.turn, static_cast<float>(heading)),
                            tried.tilt,
                            NEAR)
                    << heading << ", " << tried.turn.x << ", " << tried.turn.y;
            }
        }
    }

    TEST(TiltOfTest, IsRightNearLevelToo)
    {
        // Where a cosine says little.
        for (const float tilt : {0.01F, 0.1F, 1.0F})
        {
            EXPECT_NEAR(tiltOnceTurned({.x = tilt, .y = 0.0F, .z = 0.0F}, 0.0F), tilt, tilt * NEAR);
        }
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
