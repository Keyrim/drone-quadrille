#pragma once

#include <act_timer/timer.hpp>

#include <variant>

namespace quadrille::power
{

/** @brief Start to measure: posted by init() */
struct PowerStart
{
};

/** @brief A turn of the reports is due: posted by the call of the timer */
struct PowerTurnDue
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief What power posts to its active object, from its timer and init() */
using PowerEvent = std::variant<PowerStart, PowerTurnDue>;

} // namespace quadrille::power
