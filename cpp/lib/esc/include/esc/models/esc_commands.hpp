#pragma once

#include <array>
#include <cstddef>

namespace quadrille::esc
{

/** @brief The number of outputs of the ESC, one per motor */
inline constexpr std::size_t ESC_OUTPUTS{4};

/**
 * @brief One command per motor, the output n of the ESC at the index n - 1
 *
 * A command goes from 0, the motor stopped, to 1, the motor at full speed.
 */
using EscCommands = std::array<float, ESC_OUTPUTS>;

} // namespace quadrille::esc
