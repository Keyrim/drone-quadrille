#pragma once

#include <FreeRTOS.h>
#include <FreeRTOSConfig.h>

#include <cstddef>

namespace quadrille::rc
{

/** @brief The depth of the stack of the task of rc, in words: 4 KB, to be measured on the bench */
inline constexpr std::size_t RC_STACK_DEPTH = 1024;

/** @brief The priority of the task of rc: the one of the task of baro, just below the one of imu */
inline constexpr UBaseType_t RC_TASK_PRIORITY = configMAX_PRIORITIES - 3U;

} // namespace quadrille::rc
