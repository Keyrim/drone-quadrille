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
 * @brief Packs blocks for one neighbour into a datagram of a UDP link
 *
 * The datagram is the format byte, then each block with its length on one byte
 * (utilities/datagram_frame.hpp). A packer of ONE_BLOCK_DATAGRAM_SIZE holds one block, whatever
 * its size: one block per datagram; a packer of any other size packs by bytes. It is pure logic
 * with no lock: its owner guards it.
 */
class DatagramPacker
{
  public:
    /**
     * @brief Makes an empty packer
     * @param size The most bytes of a datagram, from ONE_BLOCK_DATAGRAM_SIZE to
     *             UDP_DATAGRAM_SIZE
     */
    explicit DatagramPacker(std::size_t size);

    /**
     * @brief Tells if a block can be appended
     * @param to The neighbour of the block
     * @param blockSize The size of the block
     * @return true if the packer is empty, or holds blocks of the same neighbour and has room for
     *         the length byte and the block; never once it holds a block when its size is
     *         ONE_BLOCK_DATAGRAM_SIZE
     */
    [[nodiscard]] bool fits(Neighbour to, std::size_t blockSize) const;

    /**
     * @brief Appends a block, after the format byte when the packer is empty
     * @param to The neighbour of the block
     * @param block The block, 1 to BLOCK_SIZE bytes; fits() must be true for it
     */
    void append(Neighbour to, std::span<const std::uint8_t> block);

    /** @return true if no block is held */
    [[nodiscard]] bool empty() const;

    /** @return The neighbour of the blocks held; meaningful when not empty() */
    [[nodiscard]] Neighbour destination() const;

    /** @return How many blocks are held */
    [[nodiscard]] std::size_t blocks() const;

    /** @return The datagram: the format byte and the blocks; empty when nothing is held */
    [[nodiscard]] std::span<const std::uint8_t> bytes() const;

    /** @brief Drops the blocks held */
    void clear();

  private:
    std::array<std::uint8_t, UDP_DATAGRAM_SIZE> m_buffer{};
    std::size_t m_limit;
    std::size_t m_used = 0;
    std::size_t m_blocks = 0;
    Neighbour m_destination = 0;
};

} // namespace quadrille::datalink
