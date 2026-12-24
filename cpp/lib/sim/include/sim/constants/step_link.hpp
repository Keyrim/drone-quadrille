#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>

namespace quadrille::sim
{

/** @brief The version of the messages of the link of a step; raised when one of them changes */
inline constexpr std::uint32_t STEP_PROTOCOL_VERSION = 1;

/** @brief The port of UDP where Gazebo listens: one drone, one Gazebo */
inline constexpr std::uint16_t STEP_UDP_PORT = 14600;

/** @brief The longest Gazebo waits for the answer of a step, in real time */
inline constexpr std::chrono::milliseconds ANSWER_TIMEOUT{1000};

/** @brief The rotors of a drone */
inline constexpr std::size_t ROTORS = 4;

} // namespace quadrille::sim
