#pragma once

#include <cstdint>
#include <span>

namespace quadrille::i2c
{

/**
 * @brief One transfer on an I2C bus: bytes written, then, when read is not empty, a repeated
 *        start and bytes read
 * @note The spans must live until the end of the transfer is told.
 */
struct I2cTransfer
{
    std::uint8_t address;                ///< The 7-bit address of the device
    std::span<const std::uint8_t> write; ///< The bytes written first
    std::span<std::uint8_t> read;        ///< The bytes read after a repeated start; empty for none
};

} // namespace quadrille::i2c
