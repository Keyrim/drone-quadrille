#pragma once

#include <cstdint>

namespace quadrille::chip
{

/** @brief An APB bus of the STM32F405 */
enum class ApbBus : std::uint8_t
{
    APB1, ///< APB1, the low-speed bus
    APB2, ///< APB2, the high-speed bus
};

/**
 * @brief Get the clock of the peripherals of an APB bus, from the clocks the chip runs at:
 *        SystemCoreClock, the clock of AHB, and the prescaler of the bus in RCC_CFGR
 * @param bus The bus
 * @return The clock of the bus, in Hz, read at each call
 */
[[nodiscard]] std::uint32_t apbClockHz(ApbBus bus);

/**
 * @brief Get the clock of the timers of an APB bus, from the clocks the chip runs at:
 *        SystemCoreClock, the clock of AHB, and the prescaler of the bus in RCC_CFGR
 * @param bus The bus
 * @return The clock of the timers of the bus, in Hz, read at each call
 */
[[nodiscard]] std::uint32_t apbTimerClockHz(ApbBus bus);

} // namespace quadrille::chip
