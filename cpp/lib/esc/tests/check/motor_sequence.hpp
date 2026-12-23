#pragma once

#include "esc/models/esc_commands.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <string_view>

namespace quadrille::esc
{

/** @brief A phase of the test sequence */
struct SequencePhase
{
    std::string_view name;                 ///< What turns, for the logs
    std::chrono::milliseconds duration;    ///< 0: left out; the last phase has no end
    std::array<float, ESC_OUTPUTS> levels; ///< The level of each motor, 0 for a stopped one
};

/** @brief The phases, in their order: stopped, each motor alone then stopped, the four, the four
 *         at the level of the climb, stopped */
using MotorSequence = std::array<SequencePhase, (2 * ESC_OUTPUTS) + 4>;

/**
 * @brief The sequence that turns each motor in its turn, then the four
 *
 * Stopped 3 s; each motor alone 2 s, then stopped 1 s; the four 2 s; the four at the level of the
 * climb 1 s; stopped, for good.
 *
 * @param names The name of each motor, for its phase; the texts must outlive the sequence
 * @param level The level of a motor that turns
 * @param climbLevel The level of the climb; 0 leaves its phase out
 * @return The sequence
 */
[[nodiscard]] MotorSequence sequenceOf(const std::array<std::string_view, ESC_OUTPUTS> &names,
                                       float level,
                                       float climbLevel);

/**
 * @brief Tells which phase of a sequence runs
 * @param sequence The sequence
 * @param elapsed The time since its start, not negative
 * @return The index of the phase, never one left out; that of the last phase once the others are
 *         over
 */
[[nodiscard]] std::size_t phaseAt(const MotorSequence &sequence, std::chrono::milliseconds elapsed);

} // namespace quadrille::esc
