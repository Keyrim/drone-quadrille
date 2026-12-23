#pragma once

#include "sim/models/sim_motors.hpp"

#include <string_view>

namespace quadrille::sim
{

/**
 * @brief Get the motors of a drone, the model quad of gazebo/
 * @param drone The name of the drone, which its motors take as their namespace
 * @return The topic they listen to, and their highest speed
 */
[[nodiscard]] SimMotors simMotorsOf(std::string_view drone);

} // namespace quadrille::sim
