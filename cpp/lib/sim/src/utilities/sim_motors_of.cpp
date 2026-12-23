#include "sim/utilities/sim_motors_of.hpp"

#include "sim/constants/gazebo_model.hpp"
#include "sim/models/sim_motors.hpp"

#include <string>
#include <string_view>

namespace quadrille::sim
{

SimMotors simMotorsOf(std::string_view drone)
{
    std::string topic{"/"};
    topic.append(drone).append("/command/motor_speed");
    return {.topic = topic, .maxSpeed = MOST_ROTOR_SPEED};
}

} // namespace quadrille::sim
