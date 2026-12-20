#pragma once

#include "baro/types/step_result.hpp"

#include <act_timer/timer.hpp>

#include <cstdint>
#include <variant>

namespace quadrille::baro
{

/** @brief Start the barometer: posted by init() */
struct BaroStart
{
};

/** @brief A step of the backend has ended: posted from the interrupt of its end */
struct BaroStepDone
{
    StepResult result{StepResult::OK}; ///< How it ended
    /** @brief The number of the step when the end was told: one that is no longer the current
     *         one is the end of a step aborted since */
    std::uint32_t step{0};
};

/** @brief A read is due: posted by the call of the periodic timer */
struct BaroReadDue
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief The step passed its deadline: posted by the call of its timer */
struct BaroStepDeadline
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief The retry is due: posted by the call of its timer */
struct BaroRetry
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief What baro posts to its active object, from its interrupt, its timers and init() */
using BaroEvent = std::variant<BaroStart, BaroStepDone, BaroReadDue, BaroStepDeadline, BaroRetry>;

} // namespace quadrille::baro
