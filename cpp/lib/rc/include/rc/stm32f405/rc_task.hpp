#pragma once

#include <FreeRTOS.h>
#include <FreeRTOSConfig.h>

#include <cstddef>

namespace quadrille::rc
{

/** @brief The depth of the stack of the task of rc, in words: 4 KB. At most 356 words used on the
 *         bench (668 free, 376 s), with the listener of rc-board-check formatting its values in
 *         this task; kept at 1024 because the listener of the flight runs in this task too */
inline constexpr std::size_t RC_STACK_DEPTH = 1024;

/** @brief The priority of the task of rc: the one of the task of baro, just below the one of imu */
inline constexpr UBaseType_t RC_TASK_PRIORITY = configMAX_PRIORITIES - 3U;

} // namespace quadrille::rc
