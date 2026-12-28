#include "attitude/constants/control_settings.hpp"
#include "attitude/utilities/mix.hpp"
#include "imu/models/vector3.hpp"
#include "motor/models/motor_spin.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <gtest/gtest.h>

#include <random>

namespace quadrille::attitude
{
namespace
{

    using imu::Vector3;
    using motor::MotorSpin;
    using motor::MotorThrusts;

    constexpr float NEAR = 1e-5F;

    /** @brief Mix, and compare the four thrusts, and whether a demand did not fit */
    void expectMix(float throttle,
                   const Vector3 &demand,
                   const MotorThrusts &expected,
                   bool isReduced,
                   MotorSpin spin = MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE)
    {
        const MixResult result = mix(throttle, demand, spin);

        const testing::Message about = testing::Message()
                                       << "throttle " << throttle << ", demand " << demand.x << ' '
                                       << demand.y << ' ' << demand.z;
        EXPECT_NEAR(result.thrusts.frontRight, expected.frontRight, NEAR) << about;
        EXPECT_NEAR(result.thrusts.rearLeft, expected.rearLeft, NEAR) << about;
        EXPECT_NEAR(result.thrusts.frontLeft, expected.frontLeft, NEAR) << about;
        EXPECT_NEAR(result.thrusts.rearRight, expected.rearRight, NEAR) << about;
        EXPECT_EQ(result.isReduced, isReduced) << about;
    }

    /** @brief Whether a thrust is one that a motor that turns may be given */
    bool isWithinLimits(float thrust)
    {
        return thrust >= IDLE_THRUST && thrust <= MOTOR_CAP;
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the throttles,
    // the demands and their thrusts are the cases themselves

    TEST(MixTest, EachAxisOnEachPlace)
    {
        expectMix(0.5F,
                  {.x = 0.1F, .y = 0.0F, .z = 0.0F},
                  {.frontRight = 0.4F, .rearLeft = 0.6F, .frontLeft = 0.6F, .rearRight = 0.4F},
                  false);
        expectMix(0.5F,
                  {.x = 0.0F, .y = 0.1F, .z = 0.0F},
                  {.frontRight = 0.4F, .rearLeft = 0.6F, .frontLeft = 0.4F, .rearRight = 0.6F},
                  false);
        expectMix(0.5F,
                  {.x = 0.0F, .y = 0.0F, .z = 0.1F},
                  {.frontRight = 0.4F, .rearLeft = 0.4F, .frontLeft = 0.6F, .rearRight = 0.6F},
                  false);
    }

    TEST(MixTest, OnlyTheYawChangesWithTheWayOfTheMotors)
    {
        constexpr MotorSpin OTHER_WAY = MotorSpin::FRONT_RIGHT_CLOCKWISE;
        expectMix(0.5F,
                  {.x = 0.1F, .y = 0.0F, .z = 0.0F},
                  {.frontRight = 0.4F, .rearLeft = 0.6F, .frontLeft = 0.6F, .rearRight = 0.4F},
                  false,
                  OTHER_WAY);
        expectMix(0.5F,
                  {.x = 0.0F, .y = 0.1F, .z = 0.0F},
                  {.frontRight = 0.4F, .rearLeft = 0.6F, .frontLeft = 0.4F, .rearRight = 0.6F},
                  false,
                  OTHER_WAY);
        expectMix(0.5F,
                  {.x = 0.0F, .y = 0.0F, .z = 0.1F},
                  {.frontRight = 0.6F, .rearLeft = 0.6F, .frontLeft = 0.4F, .rearRight = 0.4F},
                  false,
                  OTHER_WAY);
        // Reduced as the other: the yaw first.
        expectMix(0.5F,
                  {.x = 0.4F, .y = 0.0F, .z = 0.3F},
                  {.frontRight = 0.2F, .rearLeft = 1.0F, .frontLeft = 0.81F, .rearRight = 0.01F},
                  true,
                  OTHER_WAY);
    }

    TEST(MixTest, TheEndsOfTheThrottle)
    {
        expectMix(0.0F,
                  {},
                  {.frontRight = 0.01F, .rearLeft = 0.01F, .frontLeft = 0.01F, .rearRight = 0.01F},
                  false);
        expectMix(1.0F,
                  {},
                  {.frontRight = 1.0F, .rearLeft = 1.0F, .frontLeft = 1.0F, .rearRight = 1.0F},
                  false);
    }

    TEST(MixTest, TheThrottleMovesForTheDemandToFit)
    {
        expectMix(0.0F,
                  {.x = 0.1F, .y = 0.0F, .z = 0.0F},
                  {.frontRight = 0.01F, .rearLeft = 0.21F, .frontLeft = 0.21F, .rearRight = 0.01F},
                  false);
        expectMix(1.0F,
                  {.x = 0.1F, .y = 0.0F, .z = 0.0F},
                  {.frontRight = 0.8F, .rearLeft = 1.0F, .frontLeft = 1.0F, .rearRight = 0.8F},
                  false);
    }

    TEST(MixTest, TheYawIsReducedFirst)
    {
        expectMix(0.5F,
                  {.x = 0.4F, .y = 0.0F, .z = 0.3F},
                  {.frontRight = 0.01F, .rearLeft = 0.81F, .frontLeft = 1.0F, .rearRight = 0.2F},
                  true);
        // The other way.
        expectMix(0.5F,
                  {.x = -0.4F, .y = 0.0F, .z = -0.3F},
                  {.frontRight = 1.0F, .rearLeft = 0.2F, .frontLeft = 0.01F, .rearRight = 0.81F},
                  true);
    }

    TEST(MixTest, ThenTheRollAndThePitchTogether)
    {
        expectMix(0.5F,
                  {.x = 1.0F, .y = 0.0F, .z = 0.2F},
                  {.frontRight = 0.01F, .rearLeft = 1.0F, .frontLeft = 1.0F, .rearRight = 0.01F},
                  true);
        // The pitch stays the half of the roll: 0.33 and 0.165.
        expectMix(0.5F,
                  {.x = 0.6F, .y = 0.3F, .z = 0.0F},
                  {.frontRight = 0.01F, .rearLeft = 1.0F, .frontLeft = 0.67F, .rearRight = 0.34F},
                  true);
    }

    TEST(MixTest, TheYawMovesTheThrottleWithinItsRoom)
    {
        // The room alone: none is left by the throttle, at its two ends and in a hover.
        expectMix(0.0F,
                  {.x = 0.0F, .y = 0.0F, .z = 0.3F},
                  {.frontRight = 0.01F, .rearLeft = 0.01F, .frontLeft = 0.31F, .rearRight = 0.31F},
                  true);
        expectMix(0.143F,
                  {.x = 0.0F, .y = 0.0F, .z = -0.3F},
                  {.frontRight = 0.31F, .rearLeft = 0.31F, .frontLeft = 0.01F, .rearRight = 0.01F},
                  true);
        expectMix(0.9F,
                  {.x = 0.0F, .y = 0.0F, .z = 0.3F},
                  {.frontRight = 0.7F, .rearLeft = 0.7F, .frontLeft = 1.0F, .rearRight = 1.0F},
                  true);
        // More than the room: what the throttle leaves.
        expectMix(0.3F,
                  {.x = 0.0F, .y = 0.0F, .z = 0.4F},
                  {.frontRight = 0.01F, .rearLeft = 0.01F, .frontLeft = 0.59F, .rearRight = 0.59F},
                  true);
        expectMix(0.5F,
                  {.x = 0.0F, .y = 0.0F, .z = 0.3F},
                  {.frontRight = 0.2F, .rearLeft = 0.2F, .frontLeft = 0.8F, .rearRight = 0.8F},
                  false);
    }

    TEST(MixTest, NeverOutOfItsLimits)
    {
        constexpr int DRAWS = 10'000;
        constexpr unsigned SEED = 1;
        // NOLINTNEXTLINE(cert-msc32-c,cert-msc51-cpp): a fixed seed, so that a run is reproducible
        std::mt19937 random(SEED);
        std::uniform_real_distribution<float> throttles(0.0F, 1.0F);
        std::uniform_real_distribution<float> demands(-3.0F, 3.0F);
        for (int draw = 0; draw < DRAWS; ++draw)
        {
            const float throttle = throttles(random);
            const float x = demands(random);
            const float y = demands(random);
            const float z = demands(random);

            const MotorSpin spin = draw % 2 == 0 ? MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE
                                                 : MotorSpin::FRONT_RIGHT_CLOCKWISE;

            const MotorThrusts thrusts = mix(throttle, {.x = x, .y = y, .z = z}, spin).thrusts;

            ASSERT_TRUE(isWithinLimits(thrusts.frontRight) && isWithinLimits(thrusts.rearLeft) &&
                        isWithinLimits(thrusts.frontLeft) && isWithinLimits(thrusts.rearRight))
                << "throttle " << throttle << ", demand " << x << ' ' << y << ' ' << z << ": "
                << thrusts.frontRight << ' ' << thrusts.rearLeft << ' ' << thrusts.frontLeft << ' '
                << thrusts.rearRight;
        }
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
