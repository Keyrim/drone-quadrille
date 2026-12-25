#pragma once

#include <act_os/clock.hpp>

#include <chrono>

namespace quadrille::sim
{

/** @brief The time between two samples of the simulated IMU: a step of the physics of the world,
 *         and the rate of the sensor in the model (gazebo/) */
inline constexpr act::os::Clock::duration IMU_PERIOD{std::chrono::milliseconds{1}};

/** @brief How long a drone looks for Gazebo, by default, in real time */
inline constexpr std::chrono::milliseconds GAZEBO_TIMEOUT{5000};

/** @brief The time between two looks for Gazebo, in real time */
inline constexpr std::chrono::milliseconds CONNECT_PERIOD{50};

/** @brief The longest a drone waits for the answer of Gazebo to its hello, in real time */
inline constexpr std::chrono::milliseconds WELCOME_TIMEOUT{1000};

/** @brief How often the queues are emptied while no frame comes, in real time */
inline constexpr std::chrono::milliseconds IDLE_PERIOD{20};

} // namespace quadrille::sim
