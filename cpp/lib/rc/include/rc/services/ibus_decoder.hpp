#pragma once

#include "rc/models/rc_channels.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::rc
{

/**
 * @brief The decoder of the iBUS frames of the FlySky receiver
 *
 * A frame is 32 bytes: 0x20, 0x40, 14 channels of 2 bytes (low byte first, the 12 low bits are
 * the value in microseconds), then a checksum of 2 bytes (low byte first): 0xFFFF minus the sum of
 * the 30 bytes before it. The decoder holds the bytes of the frame being received between two
 * feeds: at most one frame, in fixed storage.
 */
class IbusDecoder
{
  public:
    /** @brief The size of a frame, in bytes */
    static constexpr std::size_t FRAME_SIZE{32};

    /**
     * @brief Take bytes, in the order they were received
     * @tparam OnFrame Callable with a `const RcChannels &`
     * @tparam OnDropped Callable with no argument
     * @param bytes The bytes
     * @param onFrame Called for each frame with a right checksum
     * @param onDropped Called for each frame with a wrong checksum; the search of a header
     *        restarts after the first byte of that frame, so a real frame inside it is found
     */
    template <typename OnFrame, typename OnDropped>
    void feed(std::span<const std::uint8_t> bytes, OnFrame onFrame, OnDropped onDropped)
    {
        for (const std::uint8_t byte : bytes)
        {
            push(byte);
            while (settle())
            {
                if (m_hasFrame)
                {
                    onFrame(m_channels);
                }
                else
                {
                    onDropped();
                }
            }
        }
    }

    /**
     * @brief The bytes skipped while looking for a header, outside any frame
     * @details The bytes of a dropped frame are counted by the dropped frames only.
     */
    [[nodiscard]] std::uint32_t skippedBytes() const;

  private:
    static constexpr std::uint8_t HEADER_0{0x20};
    static constexpr std::uint8_t HEADER_1{0x40};

    /** Append a byte to the frame being received */
    void push(std::uint8_t byte);
    /**
     * Drop the bytes that cannot start a frame, then close a full frame.
     * @return true when a frame was closed: m_hasFrame says if it was valid (its channels are then
     *         in m_channels)
     */
    bool settle();
    /** Drop the first byte held */
    void dropFirst();
    /** Whether the 32 bytes held have a right checksum */
    [[nodiscard]] bool checksumIsRight() const;

    std::array<std::uint8_t, FRAME_SIZE> m_frame{};
    std::size_t m_size{0};
    std::uint32_t m_skipped{0};
    std::size_t m_covered{
        0}; ///< The first bytes held that are of a dropped frame, not to be counted
    RcChannels m_channels{};
    bool m_hasFrame{false};
};

} // namespace quadrille::rc
