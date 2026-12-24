#pragma once

#include <cstdint>

namespace quadrille::sim
{

/** @brief What Gazebo answers to a drone that joins */
enum class JoinResult : std::uint8_t
{
    OK,           ///< The drone is welcome
    BUSY,         ///< Another program holds the drone
    OTHER_VERSION ///< The two ends do not speak the same version of the protocol
};

} // namespace quadrille::sim
