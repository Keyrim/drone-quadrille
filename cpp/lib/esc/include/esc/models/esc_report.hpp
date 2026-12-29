#pragma once

#include "esc/models/esc_commands.hpp"

#include <array>
#include <optional>

namespace quadrille::esc
{

/** @brief What the ESC measures for one output, as it gives it */
struct EscReport
{
    float temperature{};     ///< In degC
    float voltage{};         ///< In V
    float current{};         ///< In A
    float consumption{};     ///< In mAh
    float electricalSpeed{}; ///< In electrical turns a minute: that of the motor times its pairs of
                             ///< poles
};

/** @brief The report of each output; none for an output whose last answer was dropped */
using EscReports = std::array<std::optional<EscReport>, ESC_OUTPUTS>;

} // namespace quadrille::esc
