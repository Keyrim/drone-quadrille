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
    OK,           ///< The datagram is well formed and every frame was given
    WRONG_FORMAT, ///< The first byte is not DATAGRAM_FORMAT: a node of another format
    MALFORMED     ///< The format is right and the frames do not cut: damage
};

/** @brief The bytes of a datagram of one frame before its frame: the format byte, the length */
constexpr std::size_t ONE_FRAME_HEAD = ONE_FRAME_DATAGRAM_SIZE - FRAME_SIZE;

/**
 * @brief Writes a datagram of one frame: the format byte, the length of the frame, the frame
 * @param frame The frame, 1 to FRAME_SIZE bytes
 * @param datagram Where it is written
 * @return The datagram, in datagram
 */
inline std::span<const std::uint8_t> datagramOfOne(
    std::span<const std::uint8_t> frame,
    std::array<std::uint8_t, ONE_FRAME_DATAGRAM_SIZE> &datagram)
{
    datagram[0] = DATAGRAM_FORMAT;
    datagram[1] = static_cast<std::uint8_t>(frame.size());
    std::ranges::copy(frame, std::span(datagram).subspan(ONE_FRAME_HEAD).begin());
    return std::span<const std::uint8_t>(datagram).first(ONE_FRAME_HEAD + frame.size());
}

/**
 * @brief Cuts a datagram into its frames
 *
 * A datagram is the format byte, then one or more frames, each its length on one byte (1 to
 * FRAME_SIZE) and its bytes. The whole datagram is checked before any frame is given.
 * @tparam TCallback A callable taking a std::span<const std::uint8_t>
 * @param datagram The bytes received
 * @param onFrame Called with each frame, in order; the frame lives in the datagram
 * @return OK if the datagram is well formed and every frame was given; with no call, WRONG_FORMAT
 *         if the format byte is wrong, MALFORMED if a length is 0 or past FRAME_SIZE, a frame is
 *         cut, or there is no frame
 */
template <class TCallback>
[[nodiscard]] CutResult cutDatagram(std::span<const std::uint8_t> datagram, TCallback onFrame)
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
        if (length == 0 || length > FRAME_SIZE || datagram.size() - at - 1 < length)
        {
            return CutResult::MALFORMED;
        }
        at += 1 + length;
    }
    at = 1;
    while (at < datagram.size())
    {
        const std::size_t length = datagram[at];
        onFrame(datagram.subspan(at + 1, length));
        at += 1 + length;
    }
    return CutResult::OK;
}

} // namespace quadrille::datalink::framing
