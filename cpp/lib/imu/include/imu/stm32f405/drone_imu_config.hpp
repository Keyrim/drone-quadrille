#pragma once

#include "imu/models/imu_config.hpp"
#include "imu/models/mounting.hpp"
#include "imu/models/sensor_calibration.hpp"
#include "imu/types/axis.hpp"

namespace quadrille::imu
{

/**
 * @brief The GY-86 board of the drone: its calibration, and how it is fixed
 *        (docs/hardware/hardware.md)
 * @note The calibration belongs to one GY-86 board, where it is fixed: scripts/calibrate-imu.sh
 *       gives the values again.
 */
inline constexpr ImuConfig DRONE_IMU_CONFIG{
    .gyroscope = {},
    .accelerometer = {},
    .compass = {},
    .mounting = {.forward = Axis::MINUS_Y, .left = Axis::PLUS_X, .up = Axis::PLUS_Z},
    .up = {},
};

static_assert(isValid(DRONE_IMU_CONFIG));

} // namespace quadrille::imu
