#pragma once

#include <cstdint>

namespace quadrille::datalink
{

class AbsDatalinkDriverListener;

/**
 * @brief What a node gives to datalink: a thread that does its work, and a lock
 * @note One implementation per node, each in its own files: the target of the program picks the
 *       one it links (rules/coding-rules/cpp.md, CPP-10).
 * @note The listener is called only between start() and the return of stop(): a driver outlives
 *       the listener it is given, which stops it before it goes.
 */
class AbsDatalinkDriver
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,         ///< The thread runs
        NO_CONTEXT, ///< The thread or the task that makes the calls could not be made
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsDatalinkDriver() = default;

  public:
    /**
     * @brief Make the thread that calls the listener after each wakeUp()
     * @param listener Called after each wakeUp(), until stop() returns; several wake-ups before
     *                 a call make one call, and a wake-up during a call makes one more after it
     * @return OK if the thread runs, else why not
     */
    [[nodiscard]] virtual StartResult start(AbsDatalinkDriverListener &listener) = 0;

    /**
     * @brief Stop calling the listener
     * @note Returns once no call of the listener runs and none will come; nothing when not
     *       started. Never called from a call of the listener.
     */
    virtual void stop() = 0;

    /**
     * @brief Ask a call of the listener, in its thread
     * @note From any thread, with the lock held or not; never from an interrupt.
     */
    virtual void wakeUp() = 0;

    /**
     * @brief Take the lock that guards the state of datalink; never from an interrupt
     * @note Allowed before start(), as unlock() and wakeUp() are: the manager starts its links
     *       before the driver. A wake-up before start() is not lost: the first turn after
     *       start() serves it.
     */
    virtual void lock() = 0;

    /** @brief Release the lock taken by lock() */
    virtual void unlock() = 0;
};

} // namespace quadrille::datalink
