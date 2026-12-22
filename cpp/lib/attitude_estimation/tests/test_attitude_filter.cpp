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

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class AttitudeFilterTest : public testing::Test
    {
      protected:
        /** @brief The heading of the filter, in degrees */
        [[nodiscard]] float heading() const
        {
            return anglesOf(m_filter.orientation()).heading;
        }

        AttitudeFilter m_filter;
        MadeUpFlight m_flight{m_filter};
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the turns, the
    // durations and the limits are the cases themselves, each read where it is used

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
        flight.run(SETTLED, turns::still);
        ASSERT_GT(filter.learntOffset().x, 0.3F * DEG);

        flight.gyroscopeOffset = {};
        flight.isCompassSilent = true;
        flight.start({.x = 90.0F * DEG, .y = 0.0F, .z = 0.0F});

        EXPECT_EQ(filter.learntOffset().x, 0.0F);
        EXPECT_FALSE(filter.hasNorth());
        // With the first gains again.
        flight.run(6.0F, turns::still);
        EXPECT_LT(flight.tilt(), 2.0);
    }

    /** @brief Start off by a rotation, in radians: the filter comes to the true orientation */
    void expectCaughtUp(const Vector3 &off)
    {
        AttitudeFilter filter;
        MadeUpFlight flight(filter);
        flight.start(off);
        ASSERT_GT(flight.tilt(), 25.0);

        flight.run(6.0F, turns::still);
        EXPECT_LT(flight.tilt(), 2.0);

        flight.run(9.0F, turns::still);
        EXPECT_LT(flight.gap(), 3.0);
    }

    TEST(AttitudeFilterStartTest, AWrongStartIsCaughtUp)
    {
        for (const float angle : {30.0F * DEG, 90.0F * DEG, 150.0F * DEG})
        {
            expectCaughtUp({.x = angle, .y = 0.0F, .z = 0.0F});
            expectCaughtUp({.x = 0.0F, .y = angle, .z = 0.0F});
            expectCaughtUp({.x = 0.6F * angle, .y = -0.8F * angle, .z = 0.0F});
        }
    }

    TEST_F(AttitudeFilterTest, AnOffsetLeftIsCovered)
    {
        m_flight.gyroscopeOffset = all(0.2F);
        m_flight.start();
        m_flight.run(10.0F, turns::still);
        m_flight.forgetWorst();

        m_flight.run(60.0F, turns::everyDirection);

        EXPECT_LT(m_flight.worstGap, 2.0);
    }

    TEST_F(AttitudeFilterTest, ALargerOffsetLeftIsBounded)
    {
        m_flight.gyroscopeOffset = all(0.5F);
        m_flight.start();
        m_flight.run(10.0F, turns::still);
        m_flight.forgetWorst();

        m_flight.run(60.0F, turns::everyDirection);

        EXPECT_LT(m_flight.worstGap, 4.0);
    }

    TEST_F(AttitudeFilterTest, TheLearntOffsetIsHeld)
    {
        m_flight.gyroscopeOffset = {.x = 3.5F * DEG, .y = 0.0F, .z = 0.0F};
        m_flight.start();

        m_flight.run(60.0F, turns::still);

        EXPECT_NEAR(m_filter.learntOffset().x, 3.0F * DEG, 0.01F * DEG);
    }

    TEST_F(AttitudeFilterTest, ADisturbedFieldDoesNotTilt)
    {
        m_flight.start();
        for (const float before : {1.0F, SETTLED})
        {
            m_flight.fieldTurn = 0.0F;
            m_flight.run(before, turns::still);
            m_flight.fieldTurn = 90.0F * DEG;
            m_flight.run(5.0F, turns::still);
            ASSERT_GT(m_flight.gap(), 45.0); // The heading follows the field, as it must.
            m_flight.forgetWorst();

            m_flight.run(1.0F,
                         [](float) { return Vector3{.x = 90.0F * DEG, .y = 0.0F, .z = 0.0F}; });
            EXPECT_LT(m_flight.worstTilt, 0.2);

            m_flight.run(1.0F,
                         [](float) { return Vector3{.x = -90.0F * DEG, .y = 0.0F, .z = 0.0F}; });
        }
    }

    TEST_F(AttitudeFilterTest, AnAccelerationIsNotTheGravity)
    {
        m_flight.gyroscopeOffset = all(0.2F);
        m_flight.start();
        m_flight.run(SETTLED, turns::still);
        m_flight.forgetWorst();

        m_flight.push = {.x = 2.0F * 9.81F, .y = 0.0F, .z = 0.0F};
        m_flight.run(1.0F, turns::still);

        EXPECT_LT(m_flight.worstTilt, 1.5);
    }

    TEST_F(AttitudeFilterTest, TheThrustTakenForTheGravity)
    {
        m_flight.start();
        m_flight.run(SETTLED, turns::still);
        m_flight.run(0.25F, [](float) { return Vector3{.x = 60.0F * DEG, .y = 0.0F, .z = 0.0F}; });

        // Its norm is within 5 % of the gravity: nothing tells it from it.
        m_flight.isThrustAlone = true;
        m_flight.run(1.0F, turns::still);

        EXPECT_LT(m_flight.tilt(), 4.0);
        EXPECT_NEAR(m_filter.learntOffset().x, 0.0F, 0.05F * DEG);
    }

    TEST_F(AttitudeFilterTest, ThroughTheVertical)
    {
        m_flight.start();
        m_flight.run(SETTLED, turns::still);
        m_flight.forgetWorst();

        m_flight.run(2.0F, [](float) { return Vector3{.x = 33.0F, .y = 0.0F, .z = 0.0F}; });
        m_flight.run(2.0F, [](float) { return Vector3{.x = 0.0F, .y = 33.0F, .z = 0.0F}; });

        EXPECT_LT(m_flight.worstGap, 2.0);
        const Quaternion orientation = m_filter.orientation();
        EXPECT_TRUE(std::isfinite(orientation.w) && std::isfinite(orientation.x) &&
                    std::isfinite(orientation.y) && std::isfinite(orientation.z));
    }

    TEST_F(AttitudeFilterTest, TheFirstFieldGivesTheNorthAtOnce)
    {
        m_flight.place({.x = 0.0F, .y = 0.0F, .z = 1.0F});
        m_flight.place({.x = 0.3F, .y = 0.0F, .z = 0.0F});
        m_flight.isCompassSilent = true;
        m_flight.start();
        m_flight.run(3.0F, turns::still);

        EXPECT_FALSE(m_filter.hasNorth());
        EXPECT_NEAR(std::remainder(heading(), 360.0F), 0.0F, 0.5F);
        EXPECT_LT(m_flight.tilt(), 0.5);

        m_flight.isCompassSilent = false;
        m_flight.run(0.014F, turns::still);

        EXPECT_TRUE(m_filter.hasNorth());
        EXPECT_LT(m_flight.gap(), 2.0);
    }

    TEST_F(AttitudeFilterTest, AFieldAfterASilenceTurnsSlowly)
    {
        m_flight.start();
        m_flight.run(1.0F, turns::still);
        m_flight.isCompassSilent = true;
        m_flight.run(5.0F, turns::still);
        const float before = heading();

        m_flight.isCompassSilent = false;
        m_flight.fieldTurn = 90.0F * DEG;
        m_flight.run(0.014F, turns::still);

        const float moved = std::fabs(std::remainder(heading() - before, 360.0F));
        EXPECT_GT(moved, 1.0F);
        EXPECT_LT(moved, 5.0F);
    }

    TEST_F(AttitudeFilterTest, AFieldOutOfRangeIsRefused)
    {
        m_filter.start({.x = 0.0F, .y = 0.0F, .z = 9.81F},
                       Vector3{.x = 0.0F, .y = 21.0F, .z = -43.0F});
        const Quaternion before = m_filter.orientation();

        // 24 uT, 66 uT, then 45 uT within 10 degrees of the vertical; each to the east.
        EXPECT_EQ(m_filter.takeField({.x = 12.0F, .y = 0.0F, .z = -20.78F}),
                  FieldResult::NORM_OUT_OF_RANGE);
        EXPECT_EQ(m_filter.takeField({.x = 30.0F, .y = 0.0F, .z = -58.79F}),
                  FieldResult::NORM_OUT_OF_RANGE);
        EXPECT_EQ(m_filter.takeField({.x = 7.0F, .y = 0.0F, .z = -44.45F}),
                  FieldResult::TOO_VERTICAL);

        const Quaternion after = m_filter.orientation();
        EXPECT_EQ(after.w, before.w);
        EXPECT_EQ(after.x, before.x);
        EXPECT_EQ(after.y, before.y);
        EXPECT_EQ(after.z, before.z);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude_estimation
