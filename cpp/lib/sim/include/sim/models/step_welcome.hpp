#pragma once

#include "sim/constants/step_link.hpp"
#include "sim/types/join_result.hpp"

#include <cstdint>

namespace quadrille::sim
{

/** @brief The answer of Gazebo to a StepHello. Sent as its bytes: a change raises
 *         STEP_PROTOCOL_VERSION */
struct StepWelcome
{
    std::uint32_t version{STEP_PROTOCOL_VERSION}; ///< Of the protocol of Gazebo
    JoinResult result{JoinResult::OK};            ///< Whether the drone is welcome
    std::int64_t timeNs{0};                       ///< The simulated time, in ns
    std::int64_t stepNs{0};                       ///< The length of a step of the physics, in ns
};

} // namespace quadrille::sim
