#pragma once

#include <cstdint>

namespace quadrille::i2c
{

/** @brief The critical section of a bus that several users share */
class AbsBusGuard
{
  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsBusGuard() = default;

  public:
    /**
     * @brief Hold off the tasks and the interrupts that use the bus
     * @return What exit() puts back; so that sections nest
     * @note From a task, or from an interrupt at the priority of the bus or less urgent. Never
     *       waits for long: what runs inside is a few instructions.
     */
    [[nodiscard]] virtual std::uint32_t enter() = 0;

    /**
     * @brief Let the tasks and the interrupts that use the bus run again
     * @param previous What the matching enter() returned
     */
    virtual void exit(std::uint32_t previous) = 0;
};

} // namespace quadrille::i2c
