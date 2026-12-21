#pragma once

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

namespace quadrille::time
{

/**
 * @brief The display offset given by the OS: its time of Unix when `system` was at zero
 * @note On the laptop, whose OS knows the time of Unix at start-up
 *       (docs/architecture/concepts.md#time).
 * @param system The manager of the system clock
 * @return The time since the epoch of Unix when the time of `system` was zero
 */
[[nodiscard]] act::os::Clock::duration DisplayOffsetFromOs(
    const act::timer::AbsTimerManager &system);

} // namespace quadrille::time
