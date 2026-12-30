#include "datalink/utilities/crc32.hpp"

#include "datalink/utilities/crc32_tables.hpp"

#include <esp_attr.h>

#include <cstdint>
#include <span>

namespace quadrille::datalink::checksum
{
namespace
{
    /** @brief In the RAM: in the flash, they would take a quarter of the cache its code runs from
     */
    DRAM_ATTR constexpr Crc32Tables TABLES = makeCrc32Tables();
} // namespace

std::uint32_t crc32(std::span<const std::uint8_t> bytes)
{
    return crc32By(TABLES, bytes);
}

} // namespace quadrille::datalink::checksum
