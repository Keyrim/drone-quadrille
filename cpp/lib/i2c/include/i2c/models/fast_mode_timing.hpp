#pragma once

#include <cstdint>

namespace quadrille::i2c
{

/** @brief The registers of an I2C peripheral of the STM32F4 for the fast mode, 400 kHz */
struct FastModeTiming
{
    /** @brief Whether the clock allows the fast mode */
    enum class Result : std::uint8_t
    {
        OK,             ///< The values below are valid
        CLOCK_TOO_SLOW, ///< The clock of the peripheral is under 4 MHz, which the fast mode needs
        CLOCK_TOO_FAST  ///< The clock of the peripheral is over 42 MHz, which FREQ takes at most
    };

    Result result;       ///< Whether the other members are valid
    std::uint32_t freq;  ///< CR2.FREQ, in MHz
    std::uint32_t ccr;   ///< CCR, DUTY 0
    std::uint32_t trise; ///< TRISE
};

} // namespace quadrille::i2c
