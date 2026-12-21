#pragma once

/**
 * @file
 * @brief The varints of the rows of a record, shared by the packer and the reader
 */

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry::detail
{

/** @brief The result of reading a varint */
enum class VarintResult : std::uint8_t
{
    OK,       ///< A value was read
    TRUNCATED ///< The bytes end before the varint does, or it does not fit 64 bits
};

/** @brief The bits of a varint byte that carry the value; the high bit says another byte follows */
constexpr std::uint8_t VARINT_VALUE_MASK = 0x7F;

/** @brief The high bit of a varint byte: another byte follows */
constexpr std::uint8_t VARINT_MORE = 0x80;

/** @brief The bits of value in a varint byte */
constexpr unsigned VARINT_VALUE_BITS = 7;

/** @brief The shift that brings the sign of a 64 bits value to its lowest bit */
constexpr unsigned SIGN_SHIFT = 63;

/** @brief The most bytes a varint of 64 bits takes */
constexpr std::size_t MAX_VARINT_SIZE = 10;

/** @brief The bytes a varint takes @param value The value @return Its size, 1 to 10 */
[[nodiscard]] constexpr std::size_t varintSize(std::uint64_t value)
{
    std::size_t size = 1;
    while (value >= VARINT_MORE)
    {
        value >>= VARINT_VALUE_BITS;
        ++size;
    }
    return size;
}

/**
 * @brief Write a varint
 * @param out Where to write; room for varintSize(value) bytes from position
 * @param position Where to write in out; after the varint when it returns
 * @param value The value
 */
inline void writeVarint(std::span<std::uint8_t> out, std::size_t &position, std::uint64_t value)
{
    while (value >= VARINT_MORE)
    {
        out[position++] = static_cast<std::uint8_t>(value | VARINT_MORE);
        value >>= VARINT_VALUE_BITS;
    }
    out[position++] = static_cast<std::uint8_t>(value);
}

/**
 * @brief Read a varint
 * @param bytes The bytes
 * @param position Where to read in the bytes; after the varint if it is read
 * @param value The value read
 * @return OK, or TRUNCATED
 */
[[nodiscard]] inline VarintResult readVarint(std::span<const std::uint8_t> bytes,
                                             std::size_t &position,
                                             std::uint64_t &value)
{
    std::uint64_t result = 0;
    for (std::size_t index = 0; index < MAX_VARINT_SIZE; ++index)
    {
        if (position + index >= bytes.size())
        {
            return VarintResult::TRUNCATED;
        }
        const std::uint8_t byte = bytes[position + index];
        const std::uint64_t part = byte & VARINT_VALUE_MASK;
        if (index == MAX_VARINT_SIZE - 1 && part > 1U)
        {
            return VarintResult::TRUNCATED;
        }
        result |= part << (VARINT_VALUE_BITS * index);
        if ((byte & VARINT_MORE) == 0U)
        {
            position += index + 1;
            value = result;
            return VarintResult::OK;
        }
    }
    return VarintResult::TRUNCATED;
}

/** @brief The zigzag of a signed value, small for a value near zero */
[[nodiscard]] constexpr std::uint64_t zigzag(std::int64_t value)
{
    return (static_cast<std::uint64_t>(value) << 1U) ^
           static_cast<std::uint64_t>(value >> SIGN_SHIFT);
}

/** @brief The signed value of a zigzag */
[[nodiscard]] constexpr std::int64_t unzigzag(std::uint64_t value)
{
    return static_cast<std::int64_t>(value >> 1U) ^ -static_cast<std::int64_t>(value & 1U);
}

} // namespace quadrille::telemetry::detail
