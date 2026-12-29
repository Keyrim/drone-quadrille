#include "datalink/utilities/crc32.hpp"

#include "datalink/utilities/crc32_tables.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink::checksum
{
namespace
{
    /** @brief In the flash of the flight controller board, which it reads without waiting */
    constexpr Crc32Tables TABLES = makeCrc32Tables();
} // namespace

std::uint32_t crc32(std::span<const std::uint8_t> bytes)
{
    return crc32By(TABLES, bytes);
}

} // namespace quadrille::datalink::checksum
