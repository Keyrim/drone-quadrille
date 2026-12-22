#pragma once

#include <act_os/clock.hpp>

#include <chrono>

namespace quadrille::sim
{

/** @brief The time between two samples of the simulated IMU: a step of the physics of the world,
 *         and the rate of the sensor in the model (gazebo/) */
inline constexpr act::os::Clock::duration IMU_PERIOD{std::chrono::milliseconds{1}};

/** @brief How long a sensor may give nothing, from the first time of Gazebo on, before it is told
 *         silent; on the logical clock */
inline constexpr act::os::Clock::duration SENSOR_SILENCE{std::chrono::seconds{1}};

} // namespace quadrille::sim
