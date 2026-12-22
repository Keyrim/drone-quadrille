#pragma once

#include "attitude_estimation/models/quaternion.hpp"
#include "attitude_estimation/types/attitude_state.hpp"
#include "attitude_estimation/types/heading_state.hpp"
#include "imu/models/vector3.hpp"

#include <act_os/clock.hpp>

#include <optional>

namespace quadrille::attitude_estimation
{

/** @brief The attitude of the drone: at a sample of the IMU, or at a change of its state */
struct AttitudeData
{
    AttitudeState state{AttitudeState::STARTING}; ///< The state of the attitude
    /** @brief On the logical clock: the time of the sample, or of the change of state */
    act::os::Clock::time_point time;
    /** @brief The turn that takes a vector from the axes of the drone to those of the room; empty
     *         unless READY */
    std::optional<Quaternion> orientation;
    /** @brief The angular rate, in rad/s, in the axes of the drone, less the offset learnt; empty
     *         unless READY */
    std::optional<imu::Vector3> angularRate;
    HeadingState heading{HeadingState::DRIFTING}; ///< What the heading follows
};

} // namespace quadrille::attitude_estimation
