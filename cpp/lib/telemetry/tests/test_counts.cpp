#include "telemetry/utilities/counts.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace quadrille::telemetry
{
namespace
{

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the values,
    // the scales and the offsets of the cases are the data of the tests

    constexpr float SCALE = 0.5F;       ///< The scale of a pressure, in Pa
    constexpr float OFFSET = 101325.0F; ///< Its offset

    TEST(TelemetryCountsTest, ToCountRoundsToTheNearest)
    {
        EXPECT_EQ(toCount(1.004F, 0.01F, 0.0F), 100);
        EXPECT_EQ(toCount(1.006F, 0.01F, 0.0F), 101);
        EXPECT_EQ(toCount(-1.006F, 0.01F, 0.0F), -101);
    }

    TEST(TelemetryCountsTest, ToCountCountsFromTheOffset)
    {
        EXPECT_EQ(toCount(101325.5F, SCALE, OFFSET), 1);
        EXPECT_EQ(toCount(101325.0F, SCALE, OFFSET), 0);
    }

    TEST(TelemetryCountsTest, ToCountSaturates)
    {
        EXPECT_EQ(toCount(1e9F, 1.0F, 0.0F), 32767);
        EXPECT_EQ(toCount(-1e9F, 1.0F, 0.0F), -32768);
        EXPECT_EQ(toCount(200000.0F, SCALE, OFFSET), 32767);
        EXPECT_EQ(toCount(0.0F, SCALE, OFFSET), -32768);
    }

    TEST(TelemetryCountsTest, ANaNIsTheCountZero)
    {
        EXPECT_EQ(toCount(NAN, 1.0F, 0.0F), 0);
        EXPECT_EQ(toCount(NAN, SCALE, OFFSET), 0);
    }

    TEST(TelemetryCountsTest, FromCountScales)
    {
        EXPECT_FLOAT_EQ(fromCount(101, 0.01F, 0.0F), 1.01F);
        EXPECT_FLOAT_EQ(fromCount(-5, 2.0F, 0.0F), -10.0F);
    }

    TEST(TelemetryCountsTest, FromCountAddsTheOffset)
    {
        EXPECT_FLOAT_EQ(fromCount(-2, SCALE, OFFSET), 101324.0F);
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::telemetry
