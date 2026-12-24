#include "motor/utilities/thrust_curve.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

namespace quadrille::motor
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the curves, the
// thrusts and their commands

namespace
{

    /** A straight line, next to it, the curve of the board and the square root */
    constexpr std::array<float, 4> CURVES{0.0F, 0.01F, 0.55F, 1.0F};

} // namespace

TEST(ThrustCurveTest, PointsOfTheDesign)
{
    constexpr float TOLERANCE{0.0005F};
    EXPECT_NEAR(commandFor(0.04F, 0.0F), 0.04F, TOLERANCE);
    EXPECT_NEAR(commandFor(0.25F, 0.0F), 0.25F, TOLERANCE);
    EXPECT_NEAR(commandFor(0.5F, 0.0F), 0.5F, TOLERANCE);
    EXPECT_NEAR(commandFor(0.04F, 0.55F), 0.0809F, TOLERANCE);
    EXPECT_NEAR(commandFor(0.25F, 0.55F), 0.3795F, TOLERANCE);
    EXPECT_NEAR(commandFor(0.5F, 0.55F), 0.6284F, TOLERANCE);
    EXPECT_NEAR(commandFor(0.04F, 1.0F), 0.2F, TOLERANCE);
    EXPECT_NEAR(commandFor(0.25F, 1.0F), 0.5F, TOLERANCE);
    EXPECT_NEAR(commandFor(0.5F, 1.0F), 0.7071F, TOLERANCE);
}

TEST(ThrustCurveTest, Ends)
{
    for (const float curve : CURVES)
    {
        EXPECT_EQ(commandFor(0.0F, curve), 0.0F) << "curve " << curve;
        EXPECT_EQ(commandFor(1.0F, curve), 1.0F) << "curve " << curve;
        EXPECT_EQ(commandFor(-0.5F, curve), 0.0F) << "curve " << curve;
        EXPECT_EQ(commandFor(1.5F, curve), 1.0F) << "curve " << curve;
    }
}

TEST(ThrustCurveTest, NeverAboveOne)
{
    // The largest thrust below 1, on a curve whose rounding went one step above 1
    const float belowOne = std::nextafter(1.0F, 0.0F);
    EXPECT_LE(commandFor(belowOne, 0.506699979F), 1.0F);
}

TEST(ThrustCurveTest, AlwaysClimbs)
{
    constexpr int STEPS{1000};
    for (const float curve : CURVES)
    {
        float previous = commandFor(0.0F, curve);
        for (int i = 1; i <= STEPS; ++i)
        {
            const float command =
                commandFor(static_cast<float>(i) / static_cast<float>(STEPS), curve);
            ASSERT_GT(command, previous) << "curve " << curve << ", step " << i;
            previous = command;
        }
    }
}

TEST(ThrustCurveTest, JustAboveZeroTurns)
{
    for (const float curve : CURVES)
    {
        EXPECT_GT(commandFor(1e-6F, curve), 0.0F) << "curve " << curve;
    }
}

TEST(ThrustCurveTest, NotANumber)
{
    constexpr float NOT_A_NUMBER{std::numeric_limits<float>::quiet_NaN()};
    EXPECT_TRUE(std::isnan(commandFor(NOT_A_NUMBER, 0.55F)));
    EXPECT_TRUE(std::isnan(commandFor(NOT_A_NUMBER, 0.0F)));
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::motor
