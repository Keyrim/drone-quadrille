#pragma once

#include <cstdint>

namespace quadrille::telemetry
{

class AbsTelemetryDriverListener;

/**
 * @brief What a node gives to telemetry: a thread that does its work, and a lock
 * @note One implementation per node, each in its own files: the target of the program picks the
 *       one it links (rules/coding-rules/cpp.md, CPP-10).
 * @note The listener is called only between start() and the return of stop().
 */
class AbsTelemetryDriver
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
    virtual ~AbsTelemetryDriver() = default;

  public:
    /**
     * @brief Make the thread that calls the listener after each wakeUp()
     * @param listener Called after each wakeUp(), until stop() returns; several wake-ups before
     *                 a call make one call, and a wake-up during a call makes one more after it
     * @return OK if the thread runs, else why not
     */
    [[nodiscard]] virtual StartResult start(AbsTelemetryDriverListener &listener) = 0;

    /**
     * @brief Stop calling the listener
     * @note Returns once no call of the listener runs and none will come; nothing when not
     *       started. Never called from a call of the listener.
     */
    virtual void stop() = 0;

    /**
     * @brief Ask a call of the listener, in its thread
     * @note From any task; wake-ups merge.
     */
    virtual void wakeUp() = 0;

    /**
     * @brief Take the lock that guards the queue of samples and the count of the groups
     * @note Allowed before start().
     */
    virtual void lock() = 0;

    /** @brief Release the lock taken by lock() */
    virtual void unlock() = 0;
};

} // namespace quadrille::telemetry
