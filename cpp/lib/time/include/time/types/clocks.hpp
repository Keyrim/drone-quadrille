#pragma once

#include <act_timer/abs_timer_manager.hpp>

#include <chrono>
#include <concepts>
#include <cstdint>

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

/** @brief A length of time, in microseconds, on 64 bits */
using Duration = std::chrono::duration<std::int64_t, std::micro>;

/**
 * @brief The system clock: real time, always; 0 at the start of the program
 * @note Used for what must not go faster when a flight is played faster: a timeout on a
 *       communication, for example (docs/architecture/concepts.md#time).
 */
struct SystemClock
{
    using rep = Duration::rep;                               ///< Type of a tick count
    using period = Duration::period;                         ///< Length of a tick
    using duration = Duration;                               ///< Type of a duration
    using time_point = std::chrono::time_point<SystemClock>; ///< Type of a time point
};

/**
 * @brief The logical clock: the time of the flight; 0 at the start of the program
 * @note Real time on the drone, simulated time on the simulation platform, where it is
 *       accelerated or paused (docs/architecture/concepts.md#time).
 */
struct LogicalClock
{
    using rep = Duration::rep;                                ///< Type of a tick count
    using period = Duration::period;                          ///< Length of a tick
    using duration = Duration;                                ///< Type of a duration
    using time_point = std::chrono::time_point<LogicalClock>; ///< Type of a time point
};

/**
 * @brief A time point on the clock TClock
 * @note A time point of one clock does not convert to the other: mixing them does not compile.
 */
template <class TClock>
using TimePoint = std::chrono::time_point<TClock, Duration>;

/**
 * @brief The time shown to a person: a time of the system clock plus the display offset
 * @note Only shown, never compared nor used for a timeout. It is the time since the epoch of
 *       Unix once the display offset is known, and the time since the start of the program
 *       before.
 */
using DisplayTime = std::chrono::sys_time<Duration>;

/** @brief The two clocks of the system */
template <class TClock>
concept Clock = std::same_as<TClock, SystemClock> || std::same_as<TClock, LogicalClock>;

} // namespace quadrille::time
