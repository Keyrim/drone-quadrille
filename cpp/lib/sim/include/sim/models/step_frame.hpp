#pragma once

#include "sim/models/exact_state.hpp"
#include "sim/types/step_frame_kind.hpp"

#include <array>
#include <cstdint>

namespace quadrille::sim
{

/** @brief What Gazebo sends to a drone: a step with its sensors, or why the link ends. The vectors
 *         of its sensors are in the axes of the drone. Sent as its bytes: a change raises
 *         STEP_PROTOCOL_VERSION */
struct StepFrame
{
    StepFrameKind kind{StepFrameKind::STEP}; ///< A step, or why the link ends
    bool hasField{false};                    ///< field is new in this frame
    bool hasPressure{false};                 ///< pressure is new in this frame
    std::uint64_t number{0};                 ///< Of the frame, given back by its answer
    std::int64_t timeNs{0};                  ///< The simulated time, in ns
    std::int64_t waitedNs{0};                ///< How long Gazebo waited for the answer before, in
                                             ///< ns of real time
    std::array<float, 3> angularRate{};      ///< Of the IMU, in rad/s
    std::array<float, 3> acceleration{};     ///< Of the IMU, in m/s²
    std::array<float, 3> field{};            ///< Of the compass, in microtesla
    float pressure{0.0F};                    ///< Of the barometer, in pascal
    ExactState exact{};                      ///< Of the drone, at the time of the frame
};

} // namespace quadrille::sim
