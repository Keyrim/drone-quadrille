#pragma once

#include "sim/models/sticks.hpp"

#include <gz/msgs/joy.pb.h>

#include <chrono>

namespace quadrille::sim
{

/**
 * @brief Make the message of Gazebo that carries the sticks of a drone
 * @param sticks The sticks
 * @param time The simulated time, its stamp
 * @return The message: the state by its name in the header, under the key "state", and the axes
 *         roll, pitch, yaw and throttle, in this order, only when the state is RECEIVING
 */
[[nodiscard]] gz::msgs::Joy messageOf(const Sticks &sticks, std::chrono::nanoseconds time);

/**
 * @brief Read the sticks of a drone in a message of Gazebo
 * @param message The message, from messageOf() or not
 * @return The sticks; NO_DRONE when the message has no state that is known, or is RECEIVING without
 *         its four axes
 */
[[nodiscard]] Sticks sticksOf(const gz::msgs::Joy &message);

} // namespace quadrille::sim
