#pragma once

#include <act_timer/timer.hpp>

#include <variant>

namespace quadrille::rc
{

/** @brief Bytes came from the receiver: posted from the interrupt of the backend, one at most
 *         waiting */
struct RcReceived
{
};

/** @brief No valid frame came for LOSS_TIMEOUT: posted by the call of the timer of the loss */
struct RcLossTimeout
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief What rc posts to its active object, from the interrupt of its backend and its timer */
using RcEvent = std::variant<RcReceived, RcLossTimeout>;

} // namespace quadrille::rc
