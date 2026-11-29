#pragma once

#include "time/types/clocks.hpp"

#include <optional>

namespace quadrille::time
{

class AbsWakeUpListener;

/**
 * @brief What a node gives to one clock: its current time, a lock, and a context that runs the
 *        timeouts at their deadline
 * @note One implementation per node, or per variant, each in its own files: the target of the
 *       program picks the one it links (rules/coding-rules/cpp.md, CPP-10).
 */
class AbsClockDriver
{
  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsClockDriver() = default;

  public:
    /**
     * @brief Start the context that calls the listener at the deadlines
     * @param listener Called at each deadline reached; must outlive the driver
     * @return true if the context started, false otherwise
     */
    [[nodiscard]] virtual bool start(AbsWakeUpListener &listener) = 0;

    /**
     * @brief Get the current time of the clock, since its start
     * @note Callable from an interrupt.
     * @return The time elapsed since the start of the clock
     */
    [[nodiscard]] virtual Duration now() const = 0;

    /**
     * @brief Ask a call of the listener once the deadline is reached, in place of the previous
     *        deadline
     * @note Called with the lock held. A call of the listener with no deadline reached is
     *       allowed: the listener finds nothing to do.
     * @param deadline The time of the clock at which to call the listener; none to call it no
     *                 more
     */
    virtual void wakeUpAt(std::optional<Duration> deadline) = 0;

    /** @brief Take the lock that guards the timeouts of the clock; never from an interrupt */
    virtual void lock() = 0;

    /** @brief Release the lock taken by lock() */
    virtual void unlock() = 0;
};

} // namespace quadrille::time
