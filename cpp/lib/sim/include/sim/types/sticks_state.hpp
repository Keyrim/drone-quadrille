#pragma once

#include <cstdint>
#include <optional>
#include <string_view>

namespace quadrille::sim
{

/** @brief Whether the sticks of the pilot of a drone are known, and why when they are not */
enum class SticksState : std::uint8_t
{
    NO_RADIO,  ///< No frame of the radio came since the program of the drone started
    LOST,      ///< The radio is lost
    RECEIVING, ///< The sticks are those of the last frame of the radio
    PAUSED,    ///< Gazebo is paused, and asks the drone nothing: said by Gazebo only
    NO_DRONE   ///< No program has joined the drone: said by Gazebo only
};

/**
 * @brief The name of a state, as it is written in the messages of Gazebo
 * @param state The state
 * @return "no radio", "lost", "receiving", "paused" or "no drone"
 */
[[nodiscard]] std::string_view sticksStateName(SticksState state);

/**
 * @brief Find a state by its name
 * @param name The name, as sticksStateName() gives it
 * @return The state; none when no state has this name
 */
[[nodiscard]] std::optional<SticksState> sticksStateOf(std::string_view name);

} // namespace quadrille::sim
