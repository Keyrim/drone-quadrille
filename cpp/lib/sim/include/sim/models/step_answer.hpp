#pragma once

#include "sim/constants/step_link.hpp"
#include "sim/models/sticks.hpp"

#include <array>
#include <cstdint>

namespace quadrille::sim
{

/** @brief The answer of a drone to a frame. Sent as its bytes: a change raises
 *         STEP_PROTOCOL_VERSION */
struct StepAnswer
{
    std::uint64_t number{0};             ///< Of the frame answered
    bool hasSpeeds{false};               ///< speeds holds a command for the rotors
    std::array<double, ROTORS> speeds{}; ///< Of the rotors, in rad/s
    Sticks sticks{};                     ///< Of the pilot, to be shown
};

} // namespace quadrille::sim
