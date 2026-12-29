#pragma once

#include <cstdint>
#include <span>

namespace quadrille::datalink::checksum
{

/**
 * @brief The CRC-32 of Ethernet and zip: reflected polynomial 0xEDB88320, initial value and final
 *        XOR 0xFFFFFFFF
 * @note By tables of 4 KB, four bytes at a time: a bulk block goes through it on every node, a
 *       megabyte a second. They are in the flash, or in the RAM of the Wi-Fi module.
 * @param bytes The bytes
 * @return Their CRC; "123456789" gives 0xCBF43926
 */
[[nodiscard]] std::uint32_t crc32(std::span<const std::uint8_t> bytes);

} // namespace quadrille::datalink::checksum
