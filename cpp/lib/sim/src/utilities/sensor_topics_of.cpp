#include "sim/utilities/sensor_topics_of.hpp"

#include "sim/models/sensor_topics.hpp"

#include <string>
#include <string_view>

namespace quadrille::sim
{

SensorTopics sensorTopicsOf(std::string_view world, std::string_view drone)
{
    std::string sensors{"/world/"};
    sensors.append(world).append("/model/").append(drone).append("/link/body/sensor/");
    return {.imu = sensors + "imu/imu",
            .compass = sensors + "compass/magnetometer",
            .barometer = sensors + "barometer/air_pressure"};
}

} // namespace quadrille::sim
