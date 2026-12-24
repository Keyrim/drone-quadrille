#pragma once

namespace quadrille::sim
{

/** @brief The highest speed of a rotor, in rad/s: maxRotVelocity in the model of the drone
 *         (gazebo/) */
inline constexpr double MOST_ROTOR_SPEED = 2800.0;

/** @brief How many times slower than its speed Gazebo turns a rotor: rotorVelocitySlowdownSim in
 *         the model of the drone (gazebo/) */
inline constexpr double ROTOR_SPEED_SLOWDOWN = 10.0;

} // namespace quadrille::sim
