#pragma once

#include <cstdint>

namespace quadrille::chip::apb
{

/**
 * @brief Computes the clock of the peripherals of an APB bus of the STM32F4, from the clock of
 *        AHB and the prescaler of the bus (RM0090, 7.3.3)
 * @param hclkHz The clock of AHB, HCLK, in Hz
 * @param ppre The prescaler of the bus, its field PPRE1 or PPRE2 of RCC_CFGR, from 0 to 7: below
 *        0b100, the bus is not divided; from 0b100, it is divided by 2, 4, 8, then 16
 * @return The clock of the bus, in Hz, rounded down
 */
[[nodiscard]] std::uint32_t clockHz(std::uint32_t hclkHz, std::uint32_t ppre);

/**
 * @brief Computes the clock of the timers of an APB bus of the STM32F4, from the clock of AHB and
 *        the prescaler of the bus (RM0090, 7.2): the clock of the bus when it is not divided,
 *        twice it when it is
 * @param hclkHz The clock of AHB, HCLK, in Hz
 * @param ppre The prescaler of the bus, its field PPRE1 or PPRE2 of RCC_CFGR, from 0 to 7
 * @return The clock of the timers of the bus, in Hz
 */
[[nodiscard]] std::uint32_t timerClockHz(std::uint32_t hclkHz, std::uint32_t ppre);

} // namespace quadrille::chip::apb
