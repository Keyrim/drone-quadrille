#pragma once

#include <FreeRTOS.h>
#include <FreeRTOSConfig.h>

#include <cstddef>

namespace quadrille::imu
{

/** @brief The depth of the stack of the task of imu, in words: 4 KB. At most 346 words used on
 *         the bench (678 free, 120 s), with the listener of imu-board-check formatting its
 *         values in this task; kept at 1024 because the listener of the flight runs in this
 *         task too */
inline constexpr std::size_t IMU_STACK_DEPTH = 1024;

/** @brief The priority of the task of imu: the one of the receive tasks of the links, below the
 *         tasks of the clocks */
inline constexpr UBaseType_t IMU_TASK_PRIORITY = configMAX_PRIORITIES - 2U;

} // namespace quadrille::imu
