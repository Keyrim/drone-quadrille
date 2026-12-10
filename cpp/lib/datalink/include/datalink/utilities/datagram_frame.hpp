#pragma once

#include "datalink/constants/datalink_constants.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::framing
{

/** @brief The first byte of a datagram of a UDP link */
constexpr std::uint8_t DATAGRAM_FORMAT = 0xB1;

/** @brief What cutDatagram() did */
enum class CutResult : std::uint8_t
{
    OK,           ///< The datagram is well formed and every block was given
    WRONG_FORMAT, ///< The first byte is not DATAGRAM_FORMAT: a node of another format
    MALFORMED     ///< The format is right and the blocks do not cut: damage
};

/** @brief The bytes of a datagram of one block before its block: the format byte, the length */
constexpr std::size_t ONE_BLOCK_HEAD = ONE_BLOCK_DATAGRAM_SIZE - BLOCK_SIZE;

/**
 * @brief Writes a datagram of one block: the format byte, the length of the block, the block
 * @param block The block, 1 to BLOCK_SIZE bytes
 * @param datagram Where it is written
 * @return The datagram, in datagram
 */
inline std::span<const std::uint8_t> datagramOfOne(
    std::span<const std::uint8_t> block,
    std::array<std::uint8_t, ONE_BLOCK_DATAGRAM_SIZE> &datagram)
{
    datagram[0] = DATAGRAM_FORMAT;
    datagram[1] = static_cast<std::uint8_t>(block.size());
    std::ranges::copy(block, std::span(datagram).subspan(ONE_BLOCK_HEAD).begin());
    return std::span<const std::uint8_t>(datagram).first(ONE_BLOCK_HEAD + block.size());
}

/**
 * @brief Cuts a datagram into its blocks
 *
 * A datagram is the format byte, then one or more blocks, each its length on one byte (1 to
 * BLOCK_SIZE) and its bytes. The whole datagram is checked before any block is given.
 * @tparam TCallback A callable taking a std::span<const std::uint8_t>
 * @param datagram The bytes received
 * @param onBlock Called with each block, in order; the block lives in the datagram
 * @return OK if the datagram is well formed and every block was given; with no call, WRONG_FORMAT
 *         if the format byte is wrong, MALFORMED if a length is 0 or past BLOCK_SIZE, a block is
 *         cut, or there is no block
 */
template <class TCallback>
[[nodiscard]] CutResult cutDatagram(std::span<const std::uint8_t> datagram, TCallback onBlock)
{
    if (datagram.empty())
    {
        return CutResult::MALFORMED;
    }
    if (datagram[0] != DATAGRAM_FORMAT)
    {
        return CutResult::WRONG_FORMAT;
    }
    if (datagram.size() < 2)
    {
        return CutResult::MALFORMED;
    }
    std::size_t at = 1;
    while (at < datagram.size())
    {
        const std::size_t length = datagram[at];
        if (length == 0 || length > BLOCK_SIZE || datagram.size() - at - 1 < length)
        {
            return CutResult::MALFORMED;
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
    return CutResult::OK;
}

} // namespace quadrille::datalink::framing
