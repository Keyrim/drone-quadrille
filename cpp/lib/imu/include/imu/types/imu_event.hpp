#pragma once

#include "imu/types/step_result.hpp"

#include <act_timer/timer.hpp>

#include <cstdint>
#include <variant>

namespace quadrille::imu
{

/** @brief Start the IMU: posted by init() */
struct ImuStart
{
};

/** @brief A step of the backend has ended: posted from the interrupt of its end */
struct ImuStepDone
{
    StepResult result{StepResult::OK}; ///< How it ended
    /** @brief The number of the step when the end was told: one that is no longer the current
     *         one is the end of a step aborted since */
    std::uint32_t step{0};
};

/** @brief The IMU has a sample ready: posted from the interrupt of the data ready, one at most
 *         waiting; its time is kept apart, the latest one wins */
struct ImuDataReady
{
};

/** @brief The step passed its deadline: posted by the call of its timer */
struct ImuStepDeadline
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief No data ready came in time: posted by the call of the watchdog */
struct ImuWatchdog
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief The retry is due: posted by the call of its timer */
struct ImuRetry
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief What imu posts to its active object, from its interrupts, its timers and init() */
using ImuEvent =
    std::variant<ImuStart, ImuStepDone, ImuDataReady, ImuStepDeadline, ImuWatchdog, ImuRetry>;

} // namespace quadrille::imu
