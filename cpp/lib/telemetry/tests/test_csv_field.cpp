#include "telemetry/linux/csv_field.hpp"

#include <gtest/gtest.h>

namespace quadrille::telemetry
{
namespace
{

    TEST(CsvFieldTest, APlainTextIsLeftAsItIs)
    {
        EXPECT_EQ(csvField("imu.gyro.x [deg/s]"), "imu.gyro.x [deg/s]");
        EXPECT_EQ(csvField("-0.001500"), "-0.001500");
        EXPECT_EQ(csvField(""), "");
    }

    TEST(CsvFieldTest, ACommaIsQuoted)
    {
        EXPECT_EQ(csvField("a,b"), "\"a,b\"");
    }

    TEST(CsvFieldTest, AQuoteIsDoubledAndQuoted)
    {
        EXPECT_EQ(csvField("say \"hi\""), "\"say \"\"hi\"\"\"");
    }

    TEST(CsvFieldTest, ALineBreakIsQuoted)
    {
        EXPECT_EQ(csvField("a\nb"), "\"a\nb\"");
        EXPECT_EQ(csvField("a\rb"), "\"a\rb\"");
    }

} // namespace
} // namespace quadrille::telemetry
