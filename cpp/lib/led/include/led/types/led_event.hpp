#pragma once

#include <act_timer/timer.hpp>

#include <variant>

namespace quadrille::led
{

/** @brief The sequence to play may have changed: posted by play() */
struct LedChange
{
};

/** @brief The step of the sequence that plays has ended: posted by the call of its timer */
struct LedStepDue
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief What led posts to its active object, from play() and from its timer */
using LedEvent = std::variant<LedChange, LedStepDue>;

} // namespace quadrille::led
