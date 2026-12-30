#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/types/neighbour.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief Packs frames for one neighbour into a datagram of a UDP link
 *
 * The datagram is the format byte, then each frame with its length on one byte
 * (utilities/datagram_frame.hpp). A packer of ONE_FRAME_DATAGRAM_SIZE holds one frame, whatever
 * its size: one frame per datagram; a packer of any other size packs by bytes. It is pure logic
 * with no lock: its owner guards it.
 */
class DatagramPacker
{
  public:
    /**
     * @brief Makes an empty packer
     * @param size The most bytes of a datagram, from ONE_FRAME_DATAGRAM_SIZE to
     *             UDP_DATAGRAM_SIZE
     */
    explicit DatagramPacker(std::size_t size);

    /**
     * @brief Tells if a frame can be appended
     * @param to The neighbour of the frame
     * @param frameSize The size of the frame
     * @return true if the packer is empty, or holds frames of the same neighbour and has room for
     *         the length byte and the frame; never once it holds a frame when its size is
     *         ONE_FRAME_DATAGRAM_SIZE
     */
    [[nodiscard]] bool fits(Neighbour to, std::size_t frameSize) const;

    /**
     * @brief Appends a frame, after the format byte when the packer is empty
     * @param to The neighbour of the frame
     * @param frame The frame, 1 to FRAME_SIZE bytes; fits() must be true for it
     */
    void append(Neighbour to, std::span<const std::uint8_t> frame);

    /** @return true if no frame is held */
    [[nodiscard]] bool empty() const;

    /** @return The neighbour of the frames held; meaningful when not empty() */
    [[nodiscard]] Neighbour destination() const;

    /** @return How many frames are held */
    [[nodiscard]] std::size_t frames() const;

    /** @return The datagram: the format byte and the frames; empty when nothing is held */
    [[nodiscard]] std::span<const std::uint8_t> bytes() const;

    /** @brief Drops the frames held */
    void clear();

  private:
    std::array<std::uint8_t, UDP_DATAGRAM_SIZE> m_buffer{};
    std::size_t m_limit;
    std::size_t m_used = 0;
    std::size_t m_frames = 0;
    Neighbour m_destination = 0;
};

} // namespace quadrille::datalink
