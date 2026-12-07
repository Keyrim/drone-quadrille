#include "datalink/utilities/crc16.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink::checksum
{

namespace
{
    constexpr std::uint16_t POLYNOMIAL = 0x1021;
    constexpr std::uint16_t INITIAL_VALUE = 0xFFFF;
    constexpr std::uint16_t TOP_BIT = 0x8000;
    constexpr unsigned BITS_PER_BYTE = 8;
    constexpr unsigned BYTE_SHIFT = 8;
} // namespace

std::uint16_t crc16CcittFalse(std::span<const std::uint8_t> bytes)
{
    std::uint16_t crc = INITIAL_VALUE;
    for (const std::uint8_t byte : bytes)
    {
        crc = static_cast<std::uint16_t>(crc ^ (static_cast<std::uint16_t>(byte) << BYTE_SHIFT));
        for (unsigned bit = 0; bit < BITS_PER_BYTE; ++bit)
        {
            crc = static_cast<std::uint16_t>((crc & TOP_BIT) != 0 ? (crc << 1U) ^ POLYNOMIAL
                                                                  : crc << 1U);
        }
    }
    return crc;
}

} // namespace quadrille::datalink::checksum
