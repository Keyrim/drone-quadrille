#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/services/rate_controller.hpp"
#include "attitude/utilities/rates_towards.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"
#include "made_up_drone.hpp"
#include "motor/models/motor_spin.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

namespace quadrille::attitude
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the angles and
    // the rates are the cases themselves

    using imu::Vector3;

    constexpr float PI = std::numbers::pi_v<float>;
    constexpr float DEG = PI / 180.0F;
    constexpr float NEAR = 1e-4F;

    /** @brief A turn by an angle around one axis, in degrees */
    Quaternion turned(float x, float y, float z)
    {
        return fromRotation({.x = x * DEG, .y = y * DEG, .z = z * DEG});
    }

    void expectRate(const RateSetpoint &actual, const Vector3 &expected)
    {
        EXPECT_NEAR(actual.rate.x, expected.x, NEAR);
        EXPECT_NEAR(actual.rate.y, expected.y, NEAR);
        EXPECT_NEAR(actual.rate.z, expected.z, NEAR);
    }

    TEST(RatesTowardsTest, LevelAsksNothing)
    {
        expectRate(ratesTowards({}, {}, {}, true), {});
    }

    TEST(RatesTowardsTest, EachAngleTurnsItsAxis)
    {
        for (const float sign : {1.0F, -1.0F})
        {
            SCOPED_TRACE(sign);
            expectRate(ratesTowards({.aroundX = sign * 10.0F * DEG}, {}, {}, true),
                       {.x = sign * 80.0F * DEG, .y = 0.0F, .z = 0.0F});
            expectRate(ratesTowards({.aroundY = sign * 10.0F * DEG}, {}, {}, true),
                       {.x = 0.0F, .y = sign * 80.0F * DEG, .z = 0.0F});
        }
    }

    TEST(RatesTowardsTest, TheThrottleIsKept)
    {
        EXPECT_FLOAT_EQ(ratesTowards({.throttle = 0.3F}, {}, {}, true).throttle, 0.3F);
    }

    TEST(RatesTowardsTest, TheHeadingDoesNotCount)
    {
        for (const float heading : {0.0F, 90.0F, 200.0F})
        {
            SCOPED_TRACE(heading);
            const Quaternion orientation =
                product(turned(0.0F, 0.0F, heading), turned(5.0F, 0.0F, 0.0F));
            expectRate(ratesTowards({.aroundX = 20.0F * DEG}, orientation, {}, true),
                       {.x = 120.0F * DEG, .y = 0.0F, .z = 0.0F});
        }
    }

    TEST(RatesTowardsTest, HoldsTheAngleAsked)
    {
        const Quaternion orientation =
            product(turned(0.0F, -30.0F, 0.0F), turned(20.0F, 0.0F, 0.0F));
        expectRate(
            ratesTowards({.aroundX = 20.0F * DEG, .aroundY = -30.0F * DEG}, orientation, {}, true),
            {});
    }

    TEST(RatesTowardsTest, TheRateIsBounded)
    {
        expectRate(ratesTowards({.aroundX = 55.0F * DEG}, {}, {}, true),
                   {.x = 400.0F * DEG, .y = 0.0F, .z = 0.0F});
    }

    TEST(RatesTowardsTest, OnItsBack)
    {
        // The last one is exact: the two verticals are opposite, and no axis is the shortest.
        const std::array<Quaternion, 3> orientations{turned(180.0F, 0.0F, 0.0F),
                                                     turned(0.0F, 180.0F, 0.0F),
                                                     {.w = 0.0F, .x = 1.0F, .y = 0.0F, .z = 0.0F}};
        for (const Quaternion &orientation : orientations)
        {
            const Vector3 rate = ratesTowards({}, orientation, {}, true).rate;
            EXPECT_TRUE(std::isfinite(rate.x) && std::isfinite(rate.y) && std::isfinite(rate.z));
            EXPECT_NEAR(norm(rate), 400.0F * DEG, NEAR);
        }
    }

    TEST(RatesTowardsTest, TheYawIsAroundTheVertical)
    {
        const AngleSetpoint setpoint{.aroundY = 30.0F * DEG, .aroundVertical = 1.0F};
        const Quaternion orientation = turned(0.0F, 30.0F, 0.0F);
        // Only what the drone yaws moves its lean: around X, it follows the rate flown.
        for (const float flown : {0.0F, 0.5F, 1.0F, 1.5F})
        {
            SCOPED_TRACE(flown);
            expectRate(ratesTowards(setpoint,
                                    orientation,
                                    {.x = 0.0F, .y = 0.0F, .z = flown * 0.8660F},
                                    true),
                       {.x = -0.5F * flown, .y = 0.0F, .z = 0.8660F});
        }
    }

    TEST(RatesTowardsTest, AYawOnItsSideIsBounded)
    {
        // Around 90 degrees of lean, no turn around X and Y makes up for one around Z.
        for (const float lean : {60.0F, 80.0F, 89.9F, 90.0F, 90.1F, 100.0F, 120.0F})
        {
            SCOPED_TRACE(lean);
            const Quaternion orientation = turned(lean, 0.0F, 0.0F);
            const Vector3 still = ratesTowards({}, orientation, {}, true).rate;
            const Vector3 yawing =
                ratesTowards({}, orientation, {.x = 0.0F, .y = 0.0F, .z = 1.0F}, true).rate;
            EXPECT_LE(norm(addScaled(yawing, -1.0F, still)), 2.0F);
        }
    }

    TEST(RatesTowardsTest, NothingLevelsBeforeTheTakeOff)
    {
        const RateSetpoint rates = ratesTowards({.aroundVertical = 1.0F, .throttle = 0.05F},
                                                turned(24.0F, 0.0F, 0.0F),
                                                {.x = 0.1F, .y = 0.1F, .z = 1.0F},
                                                false);
        expectRate(rates, {.x = 0.0F, .y = 0.0F, .z = 1.0F});
        EXPECT_FLOAT_EQ(rates.throttle, 0.05F);
    }

    TEST(RatesTowardsTest, NotFiniteAsksNothing)
    {
        for (const float wrong :
             {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()})
        {
            for (float AngleSetpoint::*const field : {&AngleSetpoint::aroundX,
                                                      &AngleSetpoint::aroundY,
                                                      &AngleSetpoint::aroundVertical,
                                                      &AngleSetpoint::throttle})
            {
                AngleSetpoint setpoint{.aroundX = 0.1F,
                                       .aroundY = 0.1F,
                                       .aroundVertical = 0.1F,
                                       .throttle = 0.1F};
                setpoint.*field = wrong;
                for (const bool hasTakenOff : {false, true})
                {
                    const RateSetpoint rates = ratesTowards(setpoint, {}, {}, hasTakenOff);
                    expectRate(rates, {});
                    EXPECT_EQ(rates.throttle, 0.0F);
                }
            }
        }
    }

    /** @brief A MadeUpDrone that knows its exact orientation, and is asked angles */
    class LeaningDrone
    {
      public:
        /** @brief Take off level */
        LeaningDrone()
        {
            EXPECT_TRUE(m_controller.init());
            for (int k = 0; k < 1000; ++k)
            {
                step({.throttle = THROTTLE});
            }
        }

        /** @brief Be asked for a millisecond, and turn */
        void step(const AngleSetpoint &setpoint)
        {
            m_drone.step(
                ratesTowards(setpoint, m_orientation, m_drone.rate(), m_controller.hasTakenOff()));
            const Vector3 rate = m_drone.rate();
            m_orientation = normalized(product(
                m_orientation,
                fromRotation({.x = rate.x * SPAN, .y = rate.y * SPAN, .z = rate.z * SPAN})));
        }

        /** @return Up, in the axes of the drone */
        [[nodiscard]] Vector3 up() const
        {
            return rotate(inverse(m_orientation), {.x = 0.0F, .y = 0.0F, .z = 1.0F});
        }

        /** @return Its lean around X, in degrees, when it leans around nothing else */
        [[nodiscard]] float leanAroundX() const
        {
            return std::atan2(up().y, up().z) / DEG;
        }

        /** @return Its tilt, in degrees */
        [[nodiscard]] float tilt() const
        {
            return std::acos(std::clamp(up().z, -1.0F, 1.0F)) / DEG;
        }

        /** @brief Put it at an orientation, its rate as it is */
        void put(const Quaternion &orientation)
        {
            m_orientation = orientation;
        }

        static constexpr float THROTTLE = 0.25F;

      private:
        static constexpr float SPAN = 0.001F; ///< Between two samples, in seconds

        RateController m_controller{motor::MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE};
        MadeUpDrone m_drone{m_controller, 3};
        Quaternion m_orientation;
    };

    /** @brief How a drone took a lean, in a second */
    struct LeanTaken
    {
        int reachedMs{0};  ///< When it had 90 % of it; 0, never
        float most{0.0F};  ///< The furthest it went, in degrees
        float atEnd{0.0F}; ///< Where it was at the end, in degrees
    };

    /** @brief Ask a drone that is level for a lean around X, in degrees, for a second */
    LeanTaken leanTaken(float asked)
    {
        LeaningDrone drone;
        LeanTaken taken;
        for (int ms = 1; ms <= 1000; ++ms)
        {
            drone.step({.aroundX = asked * DEG, .throttle = LeaningDrone::THROTTLE});
            taken.atEnd = drone.leanAroundX();
            taken.most = std::max(taken.most, taken.atEnd);
            if (taken.reachedMs == 0 && taken.atEnd >= 0.9F * asked)
            {
                taken.reachedMs = ms;
            }
        }
        return taken;
    }

    TEST(AngleLoopTest, TakesALean)
    {
        for (const float asked : {30.0F, 55.0F})
        {
            SCOPED_TRACE(asked);
            const LeanTaken taken = leanTaken(asked);
            EXPECT_GT(taken.reachedMs, 0);
            EXPECT_LE(taken.reachedMs, 350);
            EXPECT_LE(taken.most, asked + 1.0F);
            EXPECT_NEAR(taken.atEnd, asked, 1.0F);
        }
    }

    TEST(AngleLoopTest, LevelsWhenReleased)
    {
        LeaningDrone drone;
        for (int ms = 1; ms <= 1000; ++ms)
        {
            drone.step({.aroundX = 55.0F * DEG, .throttle = LeaningDrone::THROTTLE});
        }
        for (int ms = 1; ms <= 1500; ++ms)
        {
            drone.step({.throttle = LeaningDrone::THROTTLE});
            if (ms >= 700)
            {
                ASSERT_LE(drone.tilt(), 1.0F) << ms << " ms";
            }
        }
    }

    TEST(AngleLoopTest, KeepsItsLeanInAYaw)
    {
        LeaningDrone drone;
        AngleSetpoint setpoint{.aroundY = 30.0F * DEG, .throttle = LeaningDrone::THROTTLE};
        for (int ms = 1; ms <= 1000; ++ms)
        {
            drone.step(setpoint);
        }
        setpoint.aroundVertical = 200.0F * DEG;
        const Vector3 wanted{.x = -std::sin(30.0F * DEG), .y = 0.0F, .z = std::cos(30.0F * DEG)};
        for (int ms = 1; ms <= 1500; ++ms)
        {
            drone.step(setpoint);
            const Vector3 up = drone.up();
            ASSERT_LE(std::atan2(norm(cross(wanted, up)), dot(wanted, up)) / DEG, 4.0F)
                << ms << " ms";
        }
    }

    /** @brief The furthest that a drone goes from a lean asked, nose down, in degrees, in a yaw of
     *         1.5 s then in the second that follows, at the throttle of a hover */
    float lostInAYaw(float lean, float yaw)
    {
        LeaningDrone drone;
        AngleSetpoint setpoint{.aroundY = lean * DEG, .throttle = 0.143F / std::cos(lean * DEG)};
        for (int ms = 1; ms <= 1000; ++ms)
        {
            drone.step(setpoint);
        }
        const Vector3 wanted{.x = -std::sin(lean * DEG), .y = 0.0F, .z = std::cos(lean * DEG)};
        float most = 0.0F;
        for (int ms = 1; ms <= 2500; ++ms)
        {
            setpoint.aroundVertical = ms <= 1500 ? yaw * DEG : 0.0F;
            drone.step(setpoint);
            const Vector3 up = drone.up();
            most = std::max(most, std::atan2(norm(cross(wanted, up)), dot(wanted, up)) / DEG);
        }
        return most;
    }

    TEST(AngleLoopTest, KeepsItsLeanInAFastYaw)
    {
        for (const float yaw : {90.0F, 400.0F, 670.0F, -670.0F})
        {
            SCOPED_TRACE(yaw);
            EXPECT_LE(lostInAYaw(30.0F, yaw), 5.0F);
            EXPECT_LE(lostInAYaw(55.0F, yaw), 10.0F);
        }
    }

    TEST(AngleLoopTest, ComesBackFromItsBack)
    {
        LeaningDrone drone;
        drone.put(turned(179.0F, 0.0F, 0.0F));
        int lastFarMs = 0;
        for (int ms = 1; ms <= 1500; ++ms)
        {
            drone.step({.throttle = LeaningDrone::THROTTLE});
            if (drone.tilt() > 3.0F)
            {
                lastFarMs = ms;
            }
        }
        EXPECT_LT(lastFarMs, 800);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
