#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

namespace quadrille::datalink::checksum
{

/** @brief The values of a byte */
inline constexpr std::size_t BYTE_VALUES = 256;

/** @brief The CRC-32 of each byte followed by 0 to 3 zero bytes ("slicing by 4"): 4 KB, that each
 *         node keeps in the memory that suits it */
using Crc32Tables = std::array<std::array<std::uint32_t, BYTE_VALUES>, sizeof(std::uint32_t)>;

/** @brief Compute the tables, at compile time @return The tables of crc32By() */
consteval Crc32Tables makeCrc32Tables()
{
    constexpr std::uint32_t POLYNOMIAL = 0xEDB88320;
    constexpr std::uint32_t BYTE_MASK = 0xFF;
    constexpr unsigned BYTE_BITS = 8;

    Crc32Tables tables{};
    for (std::uint32_t value = 0; value < tables[0].size(); ++value)
    {
        std::uint32_t crc = value;
        for (unsigned bit = 0; bit < BYTE_BITS; ++bit)
        {
            crc = (crc & 1U) != 0U ? (crc >> 1U) ^ POLYNOMIAL : crc >> 1U;
        }
        tables[0][value] = crc;
    }
    for (std::size_t zeros = 1; zeros < tables.size(); ++zeros)
    {
        for (std::size_t value = 0; value < tables[0].size(); ++value)
        {
            const std::uint32_t before = tables[zeros - 1][value];
            tables[zeros][value] = (before >> BYTE_BITS) ^ tables[0][before & BYTE_MASK];
        }
    }
    return tables;
}

/**
 * @brief Compute the CRC of crc32() by the tables given
 * @param tables The tables of makeCrc32Tables()
 * @param bytes The bytes
 * @return Their CRC
 */
[[nodiscard]] inline std::uint32_t crc32By(const Crc32Tables &tables,
                                           std::span<const std::uint8_t> bytes)
{
    // The bytes of a word are taken lowest first, as every node of the system holds them.
    static_assert(std::endian::native == std::endian::little);
    constexpr std::uint32_t ALL_ONES = 0xFFFFFFFF;
    constexpr std::uint32_t BYTE_MASK = 0xFF;
    constexpr unsigned BYTE_BITS = 8;
    constexpr std::size_t WORD_SIZE = sizeof(std::uint32_t);

    std::uint32_t crc = ALL_ONES;
    // The indices are bytes: always inside the tables.
    // NOLINTBEGIN(*-pro-bounds-constant-array-index)
    while (bytes.size() >= WORD_SIZE)
    {
        std::uint32_t word = 0;
        std::memcpy(&word, bytes.data(), WORD_SIZE);
        crc ^= word;
        crc = tables[3][crc & BYTE_MASK] ^ tables[2][(crc >> BYTE_BITS) & BYTE_MASK] ^
              tables[1][(crc >> (2 * BYTE_BITS)) & BYTE_MASK] ^ tables[0][crc >> (3 * BYTE_BITS)];
        bytes = bytes.subspan(WORD_SIZE);
    }
    for (const std::uint8_t byte : bytes)
    {
        crc = (crc >> BYTE_BITS) ^ tables[0][(crc ^ byte) & BYTE_MASK];
    }
    // NOLINTEND(*-pro-bounds-constant-array-index)
    return crc ^ ALL_ONES;
}

} // namespace quadrille::datalink::checksum
