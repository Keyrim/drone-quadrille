#pragma once

#include <cstdint>

namespace quadrille::baro
{

class AbsBaroDriverListener;

/**
 * @brief What a node gives to baro: a task that does its work, woken from a task or from an
 *        interrupt
 * @note One implementation per node, each in its own files: the target of the program picks the
 *       one it links (rules/coding-rules/cpp.md, CPP-10).
 */
class AbsBaroDriver
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,         ///< The task runs
        NO_CONTEXT, ///< The task could not be made
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsBaroDriver() = default;

  public:
    /**
     * @brief Make the task that calls the listener after each wake-up; called once
     * @param listener Called in the task after each wakeUp() or wakeUpFromInterrupt(); several
     *        wake-ups before a call make one call, and a wake-up during a call makes one more
     *        after it; must outlive the driver
     * @return OK if the task runs, else why not
     */
    [[nodiscard]] virtual StartResult start(AbsBaroDriverListener &listener) = 0;

    /** @brief Ask a call of the listener, in its task; from a task, once started */
    virtual void wakeUp() = 0;

    /** @brief Ask a call of the listener, in its task; from an interrupt, once started */
    virtual void wakeUpFromInterrupt() = 0;
};

} // namespace quadrille::baro
