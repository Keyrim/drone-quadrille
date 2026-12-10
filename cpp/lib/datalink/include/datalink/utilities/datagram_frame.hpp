#pragma once

#include "datalink/constants/datalink_constants.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::framing
{

/** @brief The first byte of a datagram of a UDP link */
constexpr std::uint8_t DATAGRAM_FORMAT = 0xB1;

/**
 * @brief Cuts a datagram into its blocks
 *
 * A datagram is the format byte, then one or more blocks, each its length on one byte (1 to
 * BLOCK_SIZE) and its bytes. The whole datagram is checked before any block is given.
 * @tparam TCallback A callable taking a std::span<const std::uint8_t>
 * @param datagram The bytes received
 * @param onBlock Called with each block, in order; the block lives in the datagram
 * @return true if the datagram is well formed and every block was given; false, with no call, if
 *         the format byte is wrong, a length is 0 or past BLOCK_SIZE, a block is cut, or there is
 *         no block
 */
template <class TCallback>
[[nodiscard]] bool cutDatagram(std::span<const std::uint8_t> datagram, TCallback onBlock)
{
    if (datagram.size() < 2 || datagram[0] != DATAGRAM_FORMAT)
    {
        return false;
    }
    std::size_t at = 1;
    while (at < datagram.size())
    {
        const std::size_t length = datagram[at];
        if (length == 0 || length > BLOCK_SIZE || datagram.size() - at - 1 < length)
        {
            return false;
        }
        at += 1 + length;
    }
    at = 1;
    while (at < datagram.size())
    {
        const std::size_t length = datagram[at];
        onBlock(datagram.subspan(at + 1, length));
        at += 1 + length;
    }
    return true;
}

} // namespace quadrille::datalink::framing
