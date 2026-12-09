#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink::ring
{

/** @brief Bytes of a circular buffer, in order: the second piece is empty unless they wrap */
struct Pieces
{
    std::span<const std::uint8_t>
        first; ///< From the read position, up to the end of the ring at most
    std::span<const std::uint8_t> second; ///< The start of the ring, up to the write position
};

/**
 * @brief Cuts the bytes a DMA wrote into a circular buffer between two positions
 * @param ring The circular buffer
 * @param from The position of the last read, in [0, ring.size())
 * @param to The position the DMA has reached, in [0, ring.size())
 * @return The bytes from `from` up to `to`, in order; none when the positions are equal
 */
[[nodiscard]] Pieces received(std::span<const std::uint8_t> ring, std::size_t from, std::size_t to);

} // namespace quadrille::datalink::ring
