#pragma once

#include <act_os/clock.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>

namespace quadrille::rc
{

/** @brief The roll stick, as the channels are numbered on the radio (1 is the first) */
inline constexpr std::size_t ROLL_CHANNEL{1};

/** @brief The pitch stick, as numbered on the radio */
inline constexpr std::size_t PITCH_CHANNEL{2};

/** @brief The throttle stick, as numbered on the radio */
inline constexpr std::size_t THROTTLE_CHANNEL{3};

/** @brief The yaw stick, as numbered on the radio */
inline constexpr std::size_t YAW_CHANNEL{4};

/** @brief The arm switch, as numbered on the radio */
inline constexpr std::size_t ARM_CHANNEL{5};

/** @brief The mode switch, as numbered on the radio */
inline constexpr std::size_t MODE_CHANNEL{6};

/** @brief The pulse width of a channel at its low end: the standard RC range */
inline constexpr std::uint16_t CHANNEL_MIN_US{1000};

/** @brief The pulse width of a channel at its high end: the standard RC range */
inline constexpr std::uint16_t CHANNEL_MAX_US{2000};

/** @brief The pulse width of a stick at its center: halfway between the ends */
inline constexpr std::uint16_t CHANNEL_CENTER_US{1500};

/** @brief The arm switch arms strictly above this width: halfway between the center and the high
 *         end, as a radio does not give the center of a switch at 1500 exactly, and a switch at the
 *         center is not armed */
inline constexpr std::uint16_t ARM_THRESHOLD_US{1750};

/** @brief The mode switch asks for angle strictly above this width, chosen as the one above: at the
 *         center, it asks for acro */
inline constexpr std::uint16_t MODE_THRESHOLD_US{1750};

/** @brief The throttle under which its stick is low, from 0 to 1; not at the limit itself */
inline constexpr float THROTTLE_LOW_LIMIT = 0.05F;

/** @brief The most frames that rc tells in one turn of its thread: those of a full receive ring of
 *         the receiver. The other backends tell one */
inline constexpr std::size_t MOST_FRAMES_A_TURN{4};

/**
 * @brief The time without a valid frame after which the radio is lost: a few frames of the
 *        receiver (one every 7 ms), long enough not to lose it on one lost frame; on the system
 *        clock
 */
inline constexpr act::os::Clock::duration LOSS_TIMEOUT{std::chrono::milliseconds{200}};

} // namespace quadrille::rc
