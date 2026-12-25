#pragma once

#include <array>

namespace quadrille::sim
{

/** @brief What Gazebo knows of a drone after a step, without the noise of a sensor. Sent as its
 *         bytes in a frame: a change raises STEP_PROTOCOL_VERSION */
struct ExactState
{
    std::array<float, 4> orientation{1.0F, 0.0F, 0.0F, 0.0F}; ///< w, x, y, z: from the axes of the
                                                              ///< drone to those of the world
    std::array<float, 3> angularRate{}; ///< In the axes of the drone, in rad/s
    std::array<float, 3> position{};    ///< East, north, up, in m
    std::array<float, 3> velocity{};    ///< East, north, up, in m/s
};

} // namespace quadrille::sim
