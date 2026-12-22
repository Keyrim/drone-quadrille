#pragma once

#include "imu/models/vector3.hpp"
#include "imu/types/compass_state.hpp"

#include <act_os/clock.hpp>

#include <optional>

namespace quadrille::imu
{

/** @brief The data of the compass, at one of its turns */
struct CompassData
{
    CompassState state{CompassState::LOST}; ///< The state of the compass
    /** @brief On the logical clock: the data ready of the sample whose step read the compass
     *  @note The compass measures on its own: the field may be older, by up to one of its
     *        periods. */
    act::os::Clock::time_point time;
    /** @brief The magnetic field, in microtesla, calibrated, in the axes of the drone, X forward,
     *         Y left, Z up; empty when LOST, or when an axis overflowed */
    std::optional<Vector3> magneticField;
};

} // namespace quadrille::imu
