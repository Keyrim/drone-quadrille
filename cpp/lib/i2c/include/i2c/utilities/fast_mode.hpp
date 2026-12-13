#pragma once

#include "i2c/models/fast_mode_timing.hpp"

#include <cstdint>

namespace quadrille::i2c::timing
{

/**
 * @brief Computes the registers of an I2C peripheral of the STM32F4 for the fast mode, at most
 *        400 kHz, with DUTY 0
 * @param pclk1Hz The clock of the peripheral (APB1), in Hz
 * @return FREQ, CCR (rounded up, so never faster than 400 kHz) and TRISE (300 ns), or why the
 *         clock does not allow the fast mode
 */
[[nodiscard]] FastModeTiming fastMode(std::uint32_t pclk1Hz);

} // namespace quadrille::i2c::timing
