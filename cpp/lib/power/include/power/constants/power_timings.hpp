#pragma once

#include "esc/models/esc_commands.hpp"

#include <act_os/clock.hpp>

#include <chrono>
#include <cstdint>

namespace quadrille::power
{

/** @brief The time the ESC is left to boot before it is first asked; on the system clock */
inline constexpr act::os::Clock::duration BOOT_DELAY{std::chrono::seconds{5}};

/** @brief The time between two turns of the reports: what the ESC has to answer; on the system
 *         clock */
inline constexpr act::os::Clock::duration TURN_PERIOD{std::chrono::milliseconds{25}};

/** @brief The turns of a round: one per output of the ESC */
inline constexpr std::uint32_t TURNS_PER_ROUND{esc::ESC_OUTPUTS};

/** @brief The rounds with no voltage in a row that lose a voltage measured: 1 s */
inline constexpr std::uint32_t ROUNDS_BEFORE_LOSS{10};

/** @brief The rounds with no voltage, from the first one, after which it is said that the ESC does
 *         not answer: 5 s */
inline constexpr std::uint32_t ROUNDS_BEFORE_NO_ANSWER{50};

} // namespace quadrille::power
