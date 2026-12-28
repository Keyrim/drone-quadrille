#include "power/utilities/battery_voltage.hpp"

#include "esc/models/esc_report.hpp"

#include <gtest/gtest.h>

#include <optional>

namespace quadrille::power
{
namespace
{

    /** @brief A report of a voltage, in V */
    std::optional<esc::EscReport> report(float voltage)
    {
        return esc::EscReport{.voltage = voltage};
    }

    TEST(BatteryVoltageTest, IsTheMeanOfTheFourReports)
    {
        const esc::EscReports reports{report(16.0F), report(16.25F), report(16.5F), report(16.75F)};

        EXPECT_EQ(batteryVoltageOf(reports), std::optional<float>{16.375F});
    }

    TEST(BatteryVoltageTest, AnOutputWithNoReportDoesNotCount)
    {
        const esc::EscReports reports{report(16.0F), std::nullopt, report(16.5F), report(16.75F)};

        const std::optional<float> voltage = batteryVoltageOf(reports);

        ASSERT_TRUE(voltage.has_value());
        EXPECT_NEAR(voltage.value_or(0.0F), 16.4167F, 0.001F);
    }

    TEST(BatteryVoltageTest, AReportOfZeroVoltsDoesNotCount)
    {
        const esc::EscReports reports{report(16.0F), report(0.0F), report(16.5F), report(16.75F)};

        const std::optional<float> voltage = batteryVoltageOf(reports);

        ASSERT_TRUE(voltage.has_value());
        EXPECT_NEAR(voltage.value_or(0.0F), 16.4167F, 0.001F);
    }

    TEST(BatteryVoltageTest, IsNoneWithNoReport)
    {
        EXPECT_EQ(batteryVoltageOf(esc::EscReports{}), std::nullopt);
    }

    TEST(BatteryVoltageTest, IsNoneWithFourReportsOfZeroVolts)
    {
        const esc::EscReports reports{report(0.0F), report(0.0F), report(0.0F), report(0.0F)};

        EXPECT_EQ(batteryVoltageOf(reports), std::nullopt);
    }

} // namespace
} // namespace quadrille::power
