#pragma once

#include "sim/constants/step_link.hpp"

#include <cstdint>

namespace quadrille::sim
{

/** @brief The first message of a drone to Gazebo. Sent as its bytes: a change raises
 *         STEP_PROTOCOL_VERSION */
struct StepHello
{
    std::uint32_t version{STEP_PROTOCOL_VERSION}; ///< Of the protocol of the drone
    std::int32_t pid{0};                          ///< The process id of the program of the drone
};

} // namespace quadrille::sim
