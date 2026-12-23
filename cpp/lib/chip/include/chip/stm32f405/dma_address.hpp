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

/**
 * @brief Get the address of half words, as the registers of the DMA of the STM32F405 take it: a
 *        number of 32 bits
 * @param halfWords The half words the DMA moves
 * @return Their address
 */
[[nodiscard]] std::uint32_t dmaAddressOf(const std::uint16_t *halfWords);

} // namespace quadrille::chip
