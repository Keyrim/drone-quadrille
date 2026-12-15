#pragma once

#include <cstdint>

namespace quadrille::chip
{

/**
 * @brief Get the address of bytes, as the registers of the DMA of the STM32F405 take it: a number
 *        of 32 bits
 * @param bytes The bytes the DMA moves
 * @return Their address
 */
[[nodiscard]] std::uint32_t dmaAddressOf(const std::uint8_t *bytes);

} // namespace quadrille::chip
