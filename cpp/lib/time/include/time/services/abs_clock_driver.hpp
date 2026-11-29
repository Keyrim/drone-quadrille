#pragma once

#include "time/types/clocks.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::time
{

class AbsWakeUpListener;

/**
 * @brief What a node gives to one clock: its current time, a lock, and a context that runs the
 *        timeouts at their deadline
 * @note One implementation per node, or per variant, each in its own files: the target of the
 *       program picks the one it links (rules/coding-rules/cpp.md, CPP-10).
 * @note The listener is called only between start() and the return of stop(): a driver outlives
 *       the listener it is given, which stops it before it goes.
 */
class AbsClockDriver
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,         ///< The context runs
        NO_CONTEXT, ///< The thread or the task that makes the calls could not be made
        NO_ALARM,   ///< The alarm that wakes up the context could not be made
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsClockDriver() = default;

  public:
    /**
     * @brief Start the context that calls the listener at the deadlines
     * @param listener Called at each deadline reached, until stop() returns
     * @return OK if the context started, else why not
     */
    [[nodiscard]] virtual StartResult start(AbsWakeUpListener &listener) = 0;

    /**
     * @brief Stop calling the listener
     * @note Returns once no call of the listener runs and none will come. Never called from a call
     *       of the listener.
     */
    virtual void stop() = 0;

    /**
     * @brief Get the current time of the clock
     * @note Callable from an interrupt.
     * @return The time of the clock, since the origin of its source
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
