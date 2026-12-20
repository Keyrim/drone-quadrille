#pragma once

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <chrono>

namespace quadrille::time
{

/**
 * @brief The timer managers of a component: it names the clock of each use
 * @note Only the program knows what is behind each reference: where both clocks are real time, one
 *       manager is given for both (docs/architecture/components/time.md).
 */
struct Clocks
{
    act::timer::AbsTimerManager &system;  ///< The system clock: real time, always
    act::timer::AbsTimerManager &logical; ///< The logical clock: the time of the flight
};

/**
 * @brief The time shown to a person: a time of the system clock plus the display offset
 * @note Only shown, never compared nor used for a timeout. It is the time since the epoch of
 *       Unix once the display offset is known, and the time since the zero of the system clock
 *       before.
 */
using DisplayTime = std::chrono::sys_time<act::os::Clock::duration>;

} // namespace quadrille::time
