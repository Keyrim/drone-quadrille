#include "attitude/constants/kalman_settings.hpp"
#include "attitude/services/error_covariance.hpp"
#include "attitude/services/kalman_filter.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"
#include "made_up_flight.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <utility>

namespace quadrille::attitude
{
namespace
{

    using imu::Vector3;
    using Where = MadeUpFlight::Where;

    constexpr float DEG = std::numbers::pi_v<float> / 180.0F;

    /** @brief The same value, in degrees, on the three axes, in radians */
    constexpr Vector3 all(float degrees)
    {
        return {.x = degrees * DEG, .y = degrees * DEG, .z = degrees * DEG};
    }

    /** @brief A made-up flight that a Kalman filter follows */
    struct Flown
    {
        explicit Flown(float drag = DRAG)
            : filter(drag)
        {
        }

        /** @brief Turn by an angle around an axis, at the rate of a stick half way */
        void turnTo(float Vector3::*axis, float degrees)
        {
            constexpr float RATE = 200.0F; // degrees/s
            Vector3 rate;
            rate.*axis = std::copysign(RATE * DEG, degrees);
            flight.run(std::fabs(degrees) / RATE, [rate](float /*time*/) { return rate; });
        }

        /** @brief Start on the ground, a little offset left on the gyroscope, then take off */
        void takeOff()
        {
            constexpr float LEFT = 0.2F; // degrees/s
            constexpr float WAIT = 5.0F;
            constexpr float HOVER = 2.0F;
            flight.gyroscopeOffset = all(LEFT);
            flight.start();
            flight.run(WAIT, turns::still);
            flight.where = Where::AIR;
            flight.run(HOVER, turns::still);
        }

        /** @brief Lean by 30 degrees for 5 s, then rest level for 5 s */
        void leanThenLevel()
        {
            constexpr float LEAN = 30.0F;
            constexpr float HELD = 5.0F;
            turnTo(&Vector3::y, LEAN);
            flight.run(HELD, turns::still);
            turnTo(&Vector3::y, -LEAN);
            flight.run(HELD, turns::still);
        }

        KalmanFilter filter;
        MadeUpFlight flight{filter};
    };

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the turns, the
    // durations and the limits are the cases themselves, each read where it is used

    TEST(KalmanFilterTest, LeansThenLevels)
    {
        Flown flown;
        flown.takeOff();

        flown.leanThenLevel();

        EXPECT_LT(flown.flight.worstTilt, 1.0);
    }

    TEST(KalmanFilterTest, SwingsFromSideToSide)
    {
        Flown flown;
        flown.takeOff();

        flown.turnTo(&Vector3::x, 30.0F);
        for (int swing = 0; swing < 5; ++swing)
        {
            flown.flight.run(0.7F, turns::still);
            flown.turnTo(&Vector3::x, -60.0F);
            flown.flight.run(0.7F, turns::still);
            flown.turnTo(&Vector3::x, 60.0F);
        }
        flown.turnTo(&Vector3::x, -30.0F);
        flown.flight.run(3.0F, turns::still);

        EXPECT_LT(flown.flight.worstTilt, 1.0);
    }

    TEST(KalmanFilterTest, AWrongDragIsBounded)
    {
        Flown half(0.5F * DRAG);
        half.takeOff();
        half.leanThenLevel();
        EXPECT_LT(half.flight.worstTilt, 20.0);

        Flown twice(2.0F * DRAG);
        twice.takeOff();
        twice.leanThenLevel();
        EXPECT_LT(twice.flight.worstTilt, 12.0);
    }

    TEST(KalmanFilterTest, KnowsItsSpeed)
    {
        Flown flown;
        flown.takeOff();
        flown.turnTo(&Vector3::y, 30.0F);
        flown.flight.run(5.0F, turns::still);

        // Within its measures: not that along the thrust, which the drag does not tell.
        EXPECT_GT(flown.filter.speed().x, 5.0F);
        EXPECT_NEAR(flown.filter.speed().x, flown.flight.speed().x, 0.5F);
        EXPECT_NEAR(flown.filter.speed().y, flown.flight.speed().y, 0.5F);
    }

    TEST(KalmanFilterTest, LearnsTheOffsetOnTheGround)
    {
        Flown flown;
        flown.flight.gyroscopeOffset = all(1.0F);
        flown.flight.start();

        flown.flight.run(20.0F, turns::still);

        EXPECT_NEAR(flown.filter.learntOffset().x, 1.0F * DEG, 0.05F * DEG);
        EXPECT_NEAR(flown.filter.learntOffset().y, 1.0F * DEG, 0.05F * DEG);
        EXPECT_LT(flown.flight.tilt(), 0.5);
    }

    TEST(KalmanFilterTest, TheLearntOffsetIsHeld)
    {
        for (const float side : {1.0F, -1.0F})
        {
            Flown flown;
            flown.flight.gyroscopeOffset = all(side * 3.5F);
            flown.flight.start();

            flown.flight.run(20.0F, turns::still);

            EXPECT_NEAR(flown.filter.learntOffset().x, side * 3.0F * DEG, 0.01F * DEG);
            EXPECT_NEAR(flown.filter.learntOffset().y, side * 3.0F * DEG, 0.01F * DEG);
            EXPECT_LT(flown.flight.tilt(), 2.5);
        }
    }

    TEST(KalmanFilterTest, AWrongStartIsCaughtUp)
    {
        for (float Vector3::*const axis : {&Vector3::x, &Vector3::y})
        {
            for (const float angle : {30.0F, 90.0F, 150.0F})
            {
                Flown flown;
                Vector3 off;
                off.*axis = angle * DEG;
                flown.flight.start(off);
                ASSERT_GT(flown.flight.tilt(), 25.0);

                flown.flight.run(6.0F, turns::still);

                EXPECT_LT(flown.flight.tilt(), 2.0) << angle;
            }
        }
    }

    TEST(KalmanFilterTest, AnArmedDroneOnASlopeKeepsItsTilt)
    {
        for (const float slope : {5.0F, 15.0F})
        {
            Flown flown;
            flown.flight.place({.x = slope * DEG, .y = 0.0F, .z = 0.0F});
            flown.flight.start();
            flown.flight.run(5.0F, turns::still);

            // The idle: the motors turn, and the drone is not in the air.
            flown.flight.thrusts = {.frontRight = 0.01F,
                                    .rearLeft = 0.01F,
                                    .frontLeft = 0.01F,
                                    .rearRight = 0.01F};
            flown.flight.run(10.0F, turns::still);

            EXPECT_LT(flown.flight.worstTilt, 0.5) << slope;
        }
    }

    TEST(KalmanFilterTest, AYawAtTheIdleIsNoTakeOff)
    {
        // The throttle at 0, a stick of the yaw makes the motors push, as does a hand that turns
        // the drone.
        constexpr float IDLE = 0.01F;
        constexpr float PUSH = 0.219F;
        for (const float hand : {0.0F, 60.0F})
        {
            Flown flown;
            flown.flight.place({.x = 5.0F * DEG, .y = 0.0F, .z = 0.0F});
            flown.flight.start();
            flown.flight.run(5.0F, turns::still);

            flown.flight.thrusts = {.frontRight = IDLE,
                                    .rearLeft = IDLE,
                                    .frontLeft = PUSH,
                                    .rearRight = PUSH};
            flown.flight.run(1.0F, [hand](float /*time*/) {
                return Vector3{.x = 0.0F, .y = 0.0F, .z = hand * DEG};
            });
            flown.flight.thrusts = {.frontRight = IDLE,
                                    .rearLeft = IDLE,
                                    .frontLeft = IDLE,
                                    .rearRight = IDLE};
            flown.flight.run(10.0F, turns::still);
            EXPECT_LT(flown.flight.worstTilt, 0.5) << hand;

            // The tilt that the take-off starts from.
            flown.flight.where = Where::AIR;
            flown.flight.run(5.0F, turns::still);
            EXPECT_LT(flown.flight.worstTilt, 1.0) << hand;
        }
    }

    TEST(KalmanFilterTest, ACutInTheAirIsNoRest)
    {
        // The cut at each place between two corrections: the mean of the samples before it and
        // after may have the norm of the gravity.
        for (std::uint32_t samples = 0; samples < UPDATE_SAMPLES; ++samples)
        {
            Flown flown;
            flown.takeOff();
            flown.turnTo(&Vector3::y, 30.0F);
            flown.flight.run(3.0F, turns::still);
            flown.flight.run(0.001F * static_cast<float>(samples), turns::still);
            ASSERT_GT(flown.flight.speed().x, 5.0F);

            flown.flight.where = Where::FALL;
            flown.flight.run(1.0F, turns::still);

            EXPECT_LT(flown.flight.worstTilt, 0.5) << samples;
        }
    }

    TEST(KalmanFilterTest, AFallSaysNothingOfTheTilt)
    {
        Flown flown;
        flown.flight.start();
        flown.flight.run(5.0F, turns::still);
        flown.flight.where = Where::AIR;
        flown.flight.run(1.0F, turns::still);

        flown.flight.where = Where::FALL;
        flown.flight.run(1.0F, [](float /*time*/) {
            return Vector3{.x = 100.0F * DEG, .y = 50.0F * DEG, .z = 0.0F};
        });

        EXPECT_LT(flown.flight.worstTilt, 0.5);
    }

    TEST(KalmanFilterTest, AFallAtSpeedSaysNothingOfTheTilt)
    {
        // Cut while it goes forward: it falls, and is not at rest.
        Flown flown;
        flown.takeOff();
        flown.turnTo(&Vector3::y, 30.0F);
        flown.flight.run(3.0F, turns::still);
        ASSERT_GT(flown.flight.speed().x, 5.0F);

        flown.flight.where = Where::FALL;
        flown.flight.run(1.0F, turns::still);

        EXPECT_LT(flown.flight.worstTilt, 0.5);
    }

    TEST(KalmanFilterTest, FlipsAtSpeedKeepTheTilt)
    {
        // The speed seen by the drone goes around with it, by 7 degrees between two corrections,
        // and the thrusts, which hold the height here, go from their least to a half meanwhile.
        constexpr float FASTEST = 700.0F * DEG;
        for (float Vector3::*const axis : {&Vector3::x, &Vector3::y})
        {
            Flown flown;
            flown.takeOff();
            flown.turnTo(&Vector3::y, 30.0F);
            flown.flight.run(5.0F, turns::still);
            Vector3 rate;
            rate.*axis = FASTEST;

            flown.flight.run(3.0F, [rate](float /*time*/) { return rate; });

            EXPECT_LT(flown.flight.worstTilt, 3.0);
        }
    }

    TEST(KalmanFilterTest, AFallOnItsSideOrItsBackIsCaughtUp)
    {
        constexpr std::array<std::pair<float, float>, 3> FALLS{
            {{90.0F, 2.0F}, {90.0F, 4.0F}, {180.0F, 4.0F}}}; // Degrees, and seconds
        for (const auto &[angle, held] : FALLS)
        {
            Flown flown;
            flown.takeOff();
            flown.flight.share = HOVER_THRUSTS.frontRight;
            flown.turnTo(&Vector3::x, angle);
            flown.flight.run(held, turns::still);
            flown.turnTo(&Vector3::x, -angle);
            EXPECT_LT(flown.flight.worstTilt, 7.0) << angle << " for " << held;
            flown.flight.share.reset();

            flown.flight.run(5.0F, turns::still);

            EXPECT_LT(flown.flight.tilt(), 2.0) << angle << " for " << held;
        }
    }

    TEST(KalmanFilterTest, ASilenceOfTheImuIsCaughtUp)
    {
        Flown flown;
        flown.takeOff();
        const auto slowly = [](float /*time*/) {
            return Vector3{.x = 20.0F * DEG, .y = 0.0F, .z = 0.0F};
        };
        flown.flight.silence(0.5F, slowly);

        flown.flight.run(10.0F, turns::still);

        EXPECT_LT(flown.flight.tilt(), 1.0);
    }

    TEST(KalmanFilterTest, ADisturbedFieldDoesNotTilt)
    {
        Flown flown;
        flown.takeOff();
        flown.flight.fieldTurn = 90.0F * DEG;
        flown.flight.run(5.0F, turns::still);
        ASSERT_GT(flown.flight.gap(), 45.0); // The heading follows the field, as it must.
        flown.flight.forgetWorst();

        flown.flight.run(1.0F, [](float /*time*/) {
            return Vector3{.x = 90.0F * DEG, .y = 0.0F, .z = 0.0F};
        });

        EXPECT_LT(flown.flight.worstTilt, 0.2);
    }

    TEST(KalmanFilterTest, AStartForgetsWhatWasKnown)
    {
        Flown flown;
        flown.takeOff();
        flown.turnTo(&Vector3::y, 30.0F);
        flown.flight.run(3.0F, turns::still);
        ASSERT_GT(std::fabs(flown.filter.learntOffset().y), 0.1F * DEG);
        ASSERT_GT(imu::norm(flown.filter.speed()), 1.0F);

        flown.flight.where = Where::GROUND;
        flown.flight.thrusts = {};
        flown.flight.gyroscopeOffset = {};
        flown.flight.isCompassSilent = true;
        flown.flight.start({.x = 90.0F * DEG, .y = 0.0F, .z = 0.0F});

        EXPECT_EQ(flown.filter.learntOffset().y, 0.0F);
        EXPECT_EQ(imu::norm(flown.filter.speed()), 0.0F);
        EXPECT_FALSE(flown.filter.hasNorth());
        flown.flight.run(6.0F, turns::still);
        EXPECT_LT(flown.flight.tilt(), 2.0);
    }

    /** @brief Check that a covariance is one: no error surer than sure, none tied to another by
     * more than both are off */
    void expectSound(const ErrorCovariance::Matrix &matrix)
    {
        for (std::size_t i = 0; i < ErrorCovariance::SIZE; ++i)
        {
            ASSERT_GT(matrix[i][i], 0.0F) << i;
            for (std::size_t j = 0; j < i; ++j)
            {
                ASSERT_EQ(matrix[i][j], matrix[j][i]) << i << ' ' << j;
                ASSERT_LE(matrix[i][j] * matrix[i][j], 1.001F * matrix[i][i] * matrix[j][j])
                    << i << ' ' << j;
            }
        }
    }

    TEST(KalmanFilterTest, TheCovarianceStaysSound)
    {
        Flown flown;
        flown.takeOff();
        flown.flight.forgetWorst();

        for (int k = 0; k < 60; ++k)
        {
            flown.leanThenLevel();
            expectSound(flown.filter.covariance().matrix());
        }

        EXPECT_LT(flown.flight.worstTilt, 0.5);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
