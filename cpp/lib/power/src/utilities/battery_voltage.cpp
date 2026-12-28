#include "power/utilities/battery_voltage.hpp"

#include "esc/models/esc_report.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::power
{

std::optional<float> batteryVoltageOf(const esc::EscReports &reports)
{
    float sum{0.0F};
    std::uint32_t counted{0};
    for (const std::optional<esc::EscReport> &report : reports)
    {
        if (report.has_value() && report->voltage > 0.0F)
        {
            sum += report->voltage;
            ++counted;
        }
    }
    if (counted == 0)
    {
        return std::nullopt;
    }
    return sum / static_cast<float>(counted);
}

} // namespace quadrille::power
