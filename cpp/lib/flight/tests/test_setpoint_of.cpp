#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "flight/constants/stick_rates.hpp"
#include "flight/utilities/setpoint_of.hpp"
#include "rc/models/rc_commands.hpp"

#include <gtest/gtest.h>

#include <array>
#include <numbers>

namespace quadrille::flight
{
namespace
{

    /** @brief The degrees in a radian */
    constexpr float DEGREES = 180.0F / std::numbers::pi_v<float>;

    /** @brief How far a rate may be from the one expected, in degrees/s */
    constexpr float NEAR = 0.01F;

    /** @brief Where a stick is, and the rate expected of it, in degrees/s */
    struct ExpectedRate
    {
        float stick; ///< From -1 to 1
        float rate;  ///< The rate, on the curve of every axis
    };

    /** @brief Check a setpoint, its rates in degrees/s */
    void expectSetpoint(const attitude::RateSetpoint &setpoint,
                        const std::array<float, 3> &rates,
                        float throttle)
    {
        EXPECT_NEAR(setpoint.rate.x * DEGREES, rates[0], NEAR);
        EXPECT_NEAR(setpoint.rate.y * DEGREES, rates[1], NEAR);
        EXPECT_NEAR(setpoint.rate.z * DEGREES, rates[2], NEAR);
        EXPECT_FLOAT_EQ(setpoint.throttle, throttle);
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the sticks
    // and the rates are the cases themselves

    TEST(SetpointOfTest, TheRatesOfAStick)
    {
        constexpr std::array<ExpectedRate, 7> EXPECTED{{{.stick = 0.0F, .rate = 0.0F},
                                                        {.stick = 0.1F, .rate = 13.0F},
                                                        {.stick = 0.5F, .rate = 185.0F},
                                                        {.stick = 1.0F, .rate = 670.0F},
                                                        {.stick = -0.1F, .rate = -13.0F},
                                                        {.stick = -0.5F, .rate = -185.0F},
                                                        {.stick = -1.0F, .rate = -670.0F}}};
        for (const StickRates &axis : {ROLL_RATES, PITCH_RATES, YAW_RATES})
        {
            for (const ExpectedRate &expected : EXPECTED)
            {
                EXPECT_NEAR(rateOf(expected.stick, axis) * DEGREES, expected.rate, NEAR)
                    << "stick " << expected.stick;
            }
        }
    }

    TEST(SetpointOfTest, ACurveOfItsOwn)
    {
        constexpr StickRates RATES{.centre = 100.0F, .most = 400.0F};

        EXPECT_NEAR(rateOf(0.5F, RATES) * DEGREES, 125.0F, NEAR);
        EXPECT_NEAR(rateOf(-1.0F, RATES) * DEGREES, -400.0F, NEAR);
    }

    TEST(SetpointOfTest, EachStickTurnsItsAxis)
    {
        // To the right, forward, to the right: the right side down, the nose down, the nose to the
        // right.
        expectSetpoint(setpointOf({.roll = 1.0F}), {670.0F, 0.0F, 0.0F}, 0.0F);
        expectSetpoint(setpointOf({.pitch = 1.0F}), {0.0F, 670.0F, 0.0F}, 0.0F);
        expectSetpoint(setpointOf({.yaw = 1.0F}), {0.0F, 0.0F, -670.0F}, 0.0F);
    }

    TEST(SetpointOfTest, TheThrottleIsTheThrust)
    {
        expectSetpoint(setpointOf({.throttle = 0.3F}), {0.0F, 0.0F, 0.0F}, 0.3F);
    }

    /** @brief Where the sticks are, and the angles expected of them, in degrees */
    struct ExpectedAngles
    {
        rc::RcCommands sticks;
        float aroundX{0};
        float aroundY{0};
    };

    TEST(AngleSetpointOfTest, TheAnglesOfTheSticks)
    {
        // Together, the two never lean the drone by more than one alone.
        constexpr std::array<ExpectedAngles, 7> EXPECTED{
            {{.sticks = {}, .aroundX = 0.0F, .aroundY = 0.0F},
             {.sticks = {.roll = 1.0F}, .aroundX = 55.0F, .aroundY = 0.0F},
             {.sticks = {.pitch = 1.0F}, .aroundX = 0.0F, .aroundY = 55.0F},
             {.sticks = {.roll = -0.5F}, .aroundX = -27.5F, .aroundY = 0.0F},
             {.sticks = {.roll = 1.0F, .pitch = 1.0F}, .aroundX = 38.89F, .aroundY = 38.89F},
             {.sticks = {.roll = -1.0F, .pitch = 0.5F}, .aroundX = -49.19F, .aroundY = 24.60F},
             {.sticks = {.roll = 0.6F, .pitch = -0.6F}, .aroundX = 33.0F, .aroundY = -33.0F}}};
        for (const ExpectedAngles &expected : EXPECTED)
        {
            const attitude::AngleSetpoint setpoint = angleSetpointOf(expected.sticks);
            EXPECT_NEAR(setpoint.aroundX * DEGREES, expected.aroundX, NEAR);
            EXPECT_NEAR(setpoint.aroundY * DEGREES, expected.aroundY, NEAR);
            EXPECT_EQ(setpoint.aroundVertical, 0.0F);
            EXPECT_EQ(setpoint.throttle, 0.0F);
        }
    }

    TEST(AngleSetpointOfTest, TheYawAndTheThrottleAreThoseOfAcro)
    {
        const attitude::AngleSetpoint setpoint = angleSetpointOf({.yaw = 1.0F, .throttle = 0.3F});

        EXPECT_EQ(setpoint.aroundX, 0.0F);
        EXPECT_EQ(setpoint.aroundY, 0.0F);
        EXPECT_NEAR(setpoint.aroundVertical * DEGREES, -670.0F, NEAR);
        EXPECT_FLOAT_EQ(setpoint.throttle, 0.3F);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::flight
