#pragma once

#include "imu/models/imu_measures.hpp"
#include "imu/types/imu_state.hpp"

#include <act_os/clock.hpp>

namespace quadrille::imu
{

/** @brief The data of the IMU: a sample, or a change of its state */
struct ImuData
{
    ImuState state{ImuState::STARTING}; ///< The state of the IMU
    /** @brief On the logical clock: a sample, the time of its data ready; a change of state, the
     *         time of the change */
    act::os::Clock::time_point time;
    /** @brief The values; each empty when not measured: not MEASURING, or the read failed */
    ImuMeasures measures;
};

} // namespace quadrille::imu
