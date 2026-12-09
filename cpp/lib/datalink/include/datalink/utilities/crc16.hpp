#pragma once

#include <cstdint>
#include <span>

namespace quadrille::datalink::checksum
{

/**
 * @brief Computes the CRC-16/CCITT-FALSE of bytes: polynomial 0x1021, initial value 0xFFFF, no
 *        reflection, no final xor
 * @param bytes The bytes to check
 * @return The CRC; 0xFFFF for no byte, 0x29B1 for the text "123456789"
 */
[[nodiscard]] std::uint16_t crc16CcittFalse(std::span<const std::uint8_t> bytes);

} // namespace quadrille::datalink::checksum
