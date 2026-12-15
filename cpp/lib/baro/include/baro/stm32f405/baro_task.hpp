#pragma once

#include <FreeRTOS.h>
#include <FreeRTOSConfig.h>

#include <cstddef>

namespace quadrille::baro
{

/** @brief The depth of the stack of the task of baro, in words: 4 KB */
inline constexpr std::size_t BARO_STACK_DEPTH = 1024;

/** @brief The priority of the task of baro: just below the one of the task of imu */
inline constexpr UBaseType_t BARO_TASK_PRIORITY = configMAX_PRIORITIES - 3U;

} // namespace quadrille::baro
