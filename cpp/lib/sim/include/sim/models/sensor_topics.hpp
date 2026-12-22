#pragma once

#include <string>

namespace quadrille::sim
{

/** @brief The topics of Gazebo on which the sensors of a drone publish; with none given, no sensor
 *         is read */
struct SensorTopics
{
    std::string imu;       ///< Of the gyroscope and the accelerometer; empty when not read
    std::string compass;   ///< Of the magnetometer; empty when not read
    std::string barometer; ///< Of the air pressure; empty when not read
};

} // namespace quadrille::sim
