#pragma once

#include "esc/models/esc_commands.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::esc
{

/** @brief The slots of a burst, one bit long each: the 16 bits of a frame, then 2 low */
inline constexpr std::size_t DSHOT_SLOTS{18};

/** @brief The length of a bit of DShot300, in ticks of a timer at 84 MHz */
inline constexpr std::uint16_t DSHOT_BIT_TICKS{280};

/** @brief How long the line is high for a 0, in ticks */
inline constexpr std::uint16_t DSHOT_ZERO_TICKS{105};

/** @brief How long the line is high for a 1, in ticks */
inline constexpr std::uint16_t DSHOT_ONE_TICKS{210};

/**
 * @brief The frames of the four outputs, as the ticks the line is high in each slot
 *
 * Ordered by slot, then by output: the output n of the slot s is at s * ESC_OUTPUTS + n - 1.
 */
using DshotBurst = std::array<std::uint16_t, DSHOT_SLOTS * ESC_OUTPUTS>;

/**
 * @brief The DShot value of a command
 *
 * The values 1 to 47, the special commands of DShot, are never returned.
 *
 * @param command The command, finite, from 0 to 1
 * @return 0, motor stop, for a command of 0; from 48 to 2047 for a command above 0
 */
[[nodiscard]] std::uint16_t dshotValueOf(float command);

/**
 * @brief The DShot frame of a value, with no telemetry request
 * @details setRequest() puts the request in the frame of a burst.
 * @param value The value, from 0 to 2047
 * @return The 16 bits of the frame, sent from the most significant: the value, the telemetry bit at
 *         0, the checksum
 */
[[nodiscard]] std::uint16_t dshotFrameOf(std::uint16_t value);

/**
 * @brief Writes the frames of four commands, none with a telemetry request
 * @param commands The commands, each finite, from 0 to 1
 * @param burst The burst to write, every slot of it
 */
void writeBurst(const EscCommands &commands, DshotBurst &burst);

/**
 * @brief Sets or takes back the telemetry request of one frame of a burst, its value unchanged
 * @param burst A burst written by writeBurst(); only the telemetry bit and the checksum of the
 *              output change
 * @param output The output, from 0 to ESC_OUTPUTS - 1
 * @param isAsking Whether the frame asks for the telemetry
 */
void setRequest(DshotBurst &burst, std::size_t output, bool isAsking);

} // namespace quadrille::esc
