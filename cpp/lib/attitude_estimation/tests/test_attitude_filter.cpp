#include "attitude_estimation/models/quaternion.hpp"
#include "attitude_estimation/services/attitude_filter.hpp"
#include "attitude_estimation/utilities/angles_of.hpp"
#include "attitude_estimation/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"
#include "made_up_flight.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <numbers>
#include <optional>

namespace quadrille::attitude_estimation
{
namespace
{

    using imu::Vector3;
    using FieldResult = AttitudeFilter::FieldResult;

    constexpr float DEG = std::numbers::pi_v<float> / 180.0F;

    /** @brief The time after which the first gains are over, in seconds */
    constexpr float SETTLED = 12.0F;

    /** @brief The same value, in degrees, on the three axes, in radians */
    constexpr Vector3 all(float degrees)
    {
        return {.x = degrees * DEG, .y = degrees * DEG, .z = degrees * DEG};
    }

    class AttitudeFilterTest : public testing::Test
    {
      protected:
        /** @brief The heading of the filter, in degrees */
        [[nodiscard]] float heading() const
        {
            return anglesOf(filter.orientation()).heading;
        }

        AttitudeFilter filter;
        MadeUpFlight flight{filter};
    };

    TEST(AttitudeFilterStartTest, StartsAtAnyAngle)
    {
        const std::array<Vector3, 6> faces{{{},
                                            {.x = 90.0F * DEG, .y = 0.0F, .z = 0.0F},
                                            {.x = -90.0F * DEG, .y = 0.0F, .z = 0.0F},
                                            {.x = 0.0F, .y = 90.0F * DEG, .z = 0.0F},
                                            {.x = 0.0F, .y = -90.0F * DEG, .z = 0.0F},
                                            {.x = 180.0F * DEG, .y = 0.0F, .z = 0.0F}}};
        for (const Vector3 &face : faces)
        {
            for (const float yaw : {0.0F, 100.0F, 250.0F})
            {
                AttitudeFilter filter;
                MadeUpFlight flight(filter);
                flight.noise = 0.0F;
                flight.place({.x = 0.0F, .y = 0.0F, .z = yaw * DEG});
                flight.place(face);

                flight.start();

                EXPECT_LT(flight.gap(), 0.1);
                EXPECT_TRUE(filter.hasNorth());
            }
        }
    }

    TEST(AttitudeFilterStartTest, StartsWithoutAFieldTheNoseUpOrDown)
    {
        // Exactly: the nose then has no horizontal part at all to take to the north.
        for (const float nose : {1.0F, -1.0F})
        {
            AttitudeFilter filter;

            filter.start({.x = nose * 9.81F, .y = 0.0F, .z = 0.0F}, std::nullopt);

            const Vector3 up = rotate(filter.orientation(), {.x = nose, .y = 0.0F, .z = 0.0F});
            EXPECT_NEAR(up.z, 1.0F, 1e-5F);
            EXPECT_FALSE(filter.hasNorth());
        }
    }

    TEST(AttitudeFilterStartTest, AStartForgetsWhatWasKnown)
    {
        AttitudeFilter filter;
        MadeUpFlight flight(filter);
        flight.gyroscopeOffset = {.x = 1.0F * DEG, .y = 0.0F, .z = 0.0F};
        flight.start();
        flight.run(SETTLED, MadeUpFlight::still);
        ASSERT_GT(filter.learntOffset().x, 0.3F * DEG);

        flight.gyroscopeOffset = {};
        flight.isCompassSilent = true;
        flight.start({.x = 90.0F * DEG, .y = 0.0F, .z = 0.0F});

        EXPECT_EQ(filter.learntOffset().x, 0.0F);
        EXPECT_FALSE(filter.hasNorth());
        // With the first gains again.
        flight.run(6.0F, MadeUpFlight::still);
        EXPECT_LT(flight.tilt(), 2.0);
    }

    TEST(AttitudeFilterStartTest, AWrongStartIsCaughtUp)
    {
        const std::array<Vector3, 3> axes{{{.x = 1.0F, .y = 0.0F, .z = 0.0F},
                                           {.x = 0.0F, .y = 1.0F, .z = 0.0F},
                                           {.x = 0.6F, .y = -0.8F, .z = 0.0F}}};
        for (const Vector3 &axis : axes)
        {
            for (const float angle : {30.0F * DEG, 90.0F * DEG, 150.0F * DEG})
            {
                AttitudeFilter filter;
                MadeUpFlight flight(filter);
                flight.start({.x = angle * axis.x, .y = angle * axis.y, .z = angle * axis.z});
                ASSERT_GT(flight.tilt(), 25.0);

                flight.run(6.0F, MadeUpFlight::still);
                EXPECT_LT(flight.tilt(), 2.0);

                flight.run(9.0F, MadeUpFlight::still);
                EXPECT_LT(flight.gap(), 3.0);
            }
        }
    }

    TEST_F(AttitudeFilterTest, AnOffsetLeftIsCovered)
    {
        flight.gyroscopeOffset = all(0.2F);
        flight.start();
        flight.run(10.0F, MadeUpFlight::still);
        flight.forgetWorst();

        flight.run(60.0F, MadeUpFlight::everyDirection);

        EXPECT_LT(flight.worstGap, 2.0);
    }

    TEST_F(AttitudeFilterTest, ALargerOffsetLeftIsBounded)
    {
        flight.gyroscopeOffset = all(0.5F);
        flight.start();
        flight.run(10.0F, MadeUpFlight::still);
        flight.forgetWorst();

        flight.run(60.0F, MadeUpFlight::everyDirection);

        EXPECT_LT(flight.worstGap, 4.0);
    }

    TEST_F(AttitudeFilterTest, TheLearntOffsetIsHeld)
    {
        flight.gyroscopeOffset = {.x = 3.5F * DEG, .y = 0.0F, .z = 0.0F};
        flight.start();

        flight.run(60.0F, MadeUpFlight::still);

        EXPECT_NEAR(filter.learntOffset().x, 3.0F * DEG, 0.01F * DEG);
    }

    TEST_F(AttitudeFilterTest, ADisturbedFieldDoesNotTilt)
    {
        flight.start();
        for (const float before : {1.0F, SETTLED})
        {
            flight.fieldTurn = 0.0F;
            flight.run(before, MadeUpFlight::still);
            flight.fieldTurn = 90.0F * DEG;
            flight.run(5.0F, MadeUpFlight::still);
            ASSERT_GT(flight.gap(), 45.0); // The heading follows the field, as it must.
            flight.forgetWorst();

            flight.run(1.0F, [](float) { return Vector3{.x = 90.0F * DEG, .y = 0.0F, .z = 0.0F}; });
            EXPECT_LT(flight.worstTilt, 0.2);

            flight.run(1.0F,
                       [](float) { return Vector3{.x = -90.0F * DEG, .y = 0.0F, .z = 0.0F}; });
        }
    }

    TEST_F(AttitudeFilterTest, AnAccelerationIsNotTheGravity)
    {
        flight.gyroscopeOffset = all(0.2F);
        flight.start();
        flight.run(SETTLED, MadeUpFlight::still);
        flight.forgetWorst();

        flight.push = {.x = 2.0F * 9.81F, .y = 0.0F, .z = 0.0F};
        flight.run(1.0F, MadeUpFlight::still);

        EXPECT_LT(flight.worstTilt, 1.5);
    }

    TEST_F(AttitudeFilterTest, TheThrustTakenForTheGravity)
    {
        flight.start();
        flight.run(SETTLED, MadeUpFlight::still);
        flight.run(0.25F, [](float) { return Vector3{.x = 60.0F * DEG, .y = 0.0F, .z = 0.0F}; });

        // Its norm is within 5 % of the gravity: nothing tells it from it.
        flight.isThrustAlone = true;
        flight.run(1.0F, MadeUpFlight::still);

        EXPECT_LT(flight.tilt(), 4.0);
        EXPECT_NEAR(filter.learntOffset().x, 0.0F, 0.05F * DEG);
    }

    TEST_F(AttitudeFilterTest, ThroughTheVertical)
    {
        flight.start();
        flight.run(SETTLED, MadeUpFlight::still);
        flight.forgetWorst();

        flight.run(2.0F, [](float) { return Vector3{.x = 33.0F, .y = 0.0F, .z = 0.0F}; });
        flight.run(2.0F, [](float) { return Vector3{.x = 0.0F, .y = 33.0F, .z = 0.0F}; });

        EXPECT_LT(flight.worstGap, 2.0);
        const Quaternion orientation = filter.orientation();
        EXPECT_TRUE(std::isfinite(orientation.w) && std::isfinite(orientation.x) &&
                    std::isfinite(orientation.y) && std::isfinite(orientation.z));
    }

    TEST_F(AttitudeFilterTest, TheFirstFieldGivesTheNorthAtOnce)
    {
        flight.place({.x = 0.0F, .y = 0.0F, .z = 1.0F});
        flight.place({.x = 0.3F, .y = 0.0F, .z = 0.0F});
        flight.isCompassSilent = true;
        flight.start();
        flight.run(3.0F, MadeUpFlight::still);

        EXPECT_FALSE(filter.hasNorth());
        EXPECT_NEAR(std::remainder(heading(), 360.0F), 0.0F, 0.5F);
        EXPECT_LT(flight.tilt(), 0.5);

        flight.isCompassSilent = false;
        flight.run(0.014F, MadeUpFlight::still);

        EXPECT_TRUE(filter.hasNorth());
        EXPECT_LT(flight.gap(), 2.0);
    }

    TEST_F(AttitudeFilterTest, AFieldAfterASilenceTurnsSlowly)
    {
        flight.start();
        flight.run(1.0F, MadeUpFlight::still);
        flight.isCompassSilent = true;
        flight.run(5.0F, MadeUpFlight::still);
        const float before = heading();

        flight.isCompassSilent = false;
        flight.fieldTurn = 90.0F * DEG;
        flight.run(0.014F, MadeUpFlight::still);

        const float moved = std::fabs(std::remainder(heading() - before, 360.0F));
        EXPECT_GT(moved, 1.0F);
        EXPECT_LT(moved, 5.0F);
    }

    TEST_F(AttitudeFilterTest, AFieldOutOfRangeIsRefused)
    {
        filter.start({.x = 0.0F, .y = 0.0F, .z = 9.81F},
                     Vector3{.x = 0.0F, .y = 21.0F, .z = -43.0F});
        const Quaternion before = filter.orientation();

        // 24 uT, 66 uT, then 45 uT within 10 degrees of the vertical; each to the east.
        EXPECT_EQ(filter.takeField({.x = 12.0F, .y = 0.0F, .z = -20.78F}),
                  FieldResult::NORM_OUT_OF_RANGE);
        EXPECT_EQ(filter.takeField({.x = 30.0F, .y = 0.0F, .z = -58.79F}),
                  FieldResult::NORM_OUT_OF_RANGE);
        EXPECT_EQ(filter.takeField({.x = 7.0F, .y = 0.0F, .z = -44.45F}),
                  FieldResult::TOO_VERTICAL);

        const Quaternion after = filter.orientation();
        EXPECT_EQ(after.w, before.w);
        EXPECT_EQ(after.x, before.x);
        EXPECT_EQ(after.y, before.y);
        EXPECT_EQ(after.z, before.z);
    }

} // namespace
} // namespace quadrille::attitude_estimation
