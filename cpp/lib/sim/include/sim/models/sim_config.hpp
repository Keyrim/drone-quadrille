#pragma once

#include "sim/models/sensor_topics.hpp"

#include <chrono>
#include <string>

namespace quadrille::sim
{

/** @brief What SimManager reads from Gazebo; with no value given, its clock only */
struct SimConfig
{
    std::string clockTopic{"/clock"}; ///< The topic of the clock of Gazebo
    /** @brief How long init() waits, in real time, for the first time of Gazebo */
    std::chrono::milliseconds firstClockTimeout{5'000};
    SensorTopics sensors{}; ///< The sensors read
};

} // namespace quadrille::sim
