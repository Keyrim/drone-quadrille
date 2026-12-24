#pragma once

#include <cstdint>

namespace quadrille::sim
{

/** @brief How a drone joins Gazebo */
enum class StepTransportKind : std::uint8_t
{
    UNIX, ///< Over a Unix socket, by the name of the drone
    UDP   ///< Over UDP, by a port
};

} // namespace quadrille::sim
