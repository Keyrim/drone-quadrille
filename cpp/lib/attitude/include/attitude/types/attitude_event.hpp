#pragma once

#include <act_timer/timer.hpp>

#include <variant>

namespace quadrille::attitude
{

/** @brief imu told a sample or a change of state: posted by its call, one at most waiting; the data
 *         is kept apart, the last one wins */
struct AttitudeImuDeposit
{
};

/** @brief The IMU told nothing for BACKUP_PERIOD: posted by the call of the timer */
struct AttitudeBackup
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief What wakes the loop of attitude: posted to its active object by imu and by its timer */
using AttitudeEvent = std::variant<AttitudeImuDeposit, AttitudeBackup>;

} // namespace quadrille::attitude
