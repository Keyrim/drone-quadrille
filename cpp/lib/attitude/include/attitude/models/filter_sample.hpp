#pragma once

#include "imu/models/vector3.hpp"
#include "motor/models/motor_thrusts.hpp"

namespace quadrille::attitude
{

/** @brief What a filter is given at each sample of the IMU, in the axes of the drone */
struct FilterSample
{
    imu::Vector3 angularRate;    ///< In rad/s
    imu::Vector3 acceleration;   ///< In m/s^2: at rest, up, of the norm of the gravity
    float span{0};               ///< The time since the sample before, in seconds
    motor::MotorThrusts thrusts; ///< Those given to motor before the sample, which the motors
                                 ///< followed until it; four 0: the motors are cut
    bool hasTakenOff{false};     ///< RateController::hasTakenOff() then: until it is so, the
                                 ///< motors may turn, and the drone is on the ground
};

} // namespace quadrille::attitude
