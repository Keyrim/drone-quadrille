#pragma once

#include "i2c/services/abs_bus_guard.hpp"

#include <cstdint>

namespace quadrille::i2c
{

/**
 * @brief The critical section of the I2C bus of the flight controller board: the interrupts
 *        masked up to the priority of FreeRTOS (BASEPRI), as its own critical sections do
 *
 * It holds off the interrupts of the bus, the switch of tasks, and any interrupt that may call
 * FreeRTOS.
 */
class BasepriBusGuard final : public AbsBusGuard
{
  public:
    /** @brief Raise BASEPRI to the priority of FreeRTOS; from a task or from an interrupt
     *  @return The BASEPRI before, which exit() puts back */
    [[nodiscard]] std::uint32_t enter() override;

    /** @brief Put BASEPRI back
     *  @param previous What the matching enter() returned */
    void exit(std::uint32_t previous) override;
};

} // namespace quadrille::i2c
