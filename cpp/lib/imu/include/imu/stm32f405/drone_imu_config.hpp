#pragma once

#include "imu/models/imu_config.hpp"
#include "imu/models/mounting.hpp"
#include "imu/models/vector3.hpp"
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
    .mounting = {.forward = Axis::MINUS_Y, .left = Axis::PLUS_X, .up = Axis::PLUS_Z},
    // Found on 2026-12-22, at the desk of the bench, whose metal the compass sees: provisional, to
    // find again outside, once the GY-86 is fixed on the drone.
    .gyroscope = {.offset = {.x = 0.0187F, .y = 0.0039F, .z = 0.0159F},
                  .scale = {.x = 1.0082F, .y = 0.9999F, .z = 1.0001F}},
    .accelerometer = {.offset = {.x = 0.3587F, .y = -0.0319F, .z = -0.5355F},
                      .scale = {.x = 0.9986F, .y = 1.0034F, .z = 0.9885F}},
    .compass = {.offset = {.x = -3.9726F, .y = -7.9206F, .z = -4.2874F},
                .scale = {.x = 0.9386F, .y = 0.9909F, .z = 1.0752F}},
    .up = Vector3{.x = -0.0036F, .y = 0.0264F, .z = 0.9996F},
};

static_assert(isValid(DRONE_IMU_CONFIG));

} // namespace quadrille::imu
