#pragma once

#include "sim/models/sensor_topics.hpp"
#include "sim/models/sim_motors.hpp"

#include <chrono>
#include <string>

namespace quadrille::sim
{

/** @brief How long init() waits for the first time of Gazebo, by default */
inline constexpr std::chrono::milliseconds FIRST_CLOCK_TIMEOUT{std::chrono::seconds{5}};

/** @brief What SimManager reads from Gazebo and sends to it; by default, its clock only */
struct SimConfig
{
    std::string clockTopic{"/clock"}; ///< The topic of the clock of Gazebo
    /** @brief How long init() waits, in real time, for the first time of Gazebo */
    std::chrono::milliseconds firstClockTimeout{FIRST_CLOCK_TIMEOUT};
    SensorTopics sensors{}; ///< The sensors read
    SimMotors motors{};     ///< The motors turned
};

} // namespace quadrille::sim
