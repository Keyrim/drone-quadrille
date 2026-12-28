#pragma once

#include "esc/models/esc_report.hpp"

#include <optional>

namespace quadrille::power
{

/**
 * @brief The voltage of the battery from the reports of the outputs: the mean of their voltages
 * @param reports The reports; an output with none, or with a voltage of 0, does not count, as an
 *        ESC that answers is powered
 * @return The voltage, in V; none when no report counts
 */
[[nodiscard]] std::optional<float> batteryVoltageOf(const esc::EscReports &reports);

} // namespace quadrille::power
