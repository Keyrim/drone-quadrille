#pragma once

#include "sim/models/sensor_topics.hpp"

#include <string_view>

namespace quadrille::sim
{

/**
 * @brief Get the topics of the three sensors of a drone, the model quad of gazebo/
 * @param world The name of the world
 * @param drone The name of the drone in the world
 * @return The topics that Gazebo gives the sensors by default
 */
[[nodiscard]] SensorTopics sensorTopicsOf(std::string_view world, std::string_view drone);

} // namespace quadrille::sim
