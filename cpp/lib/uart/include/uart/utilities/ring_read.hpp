#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::uart::ring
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

/**
 * @brief Tells whether the DMA lapped the reader of a circular buffer, from the marks of the half
 *        and of the end of the buffer that the DMA passed between two reads
 * @note Between two reads, a reader that keeps up sees two marks at most: the DMA wrote less than
 *       the whole buffer. A third one means that it wrote over bytes not read yet. A lap by less
 *       than half the buffer is not seen; a read within a byte of a lap may be taken for one, as a
 *       mark may count with the read before or after its bytes. One mark from the interrupt and one
 *       read at once: the count is atomic. The marks passed while the interrupt cannot run, the
 *       core held by a debugger as it attaches, give one call of it: the laps they hide are not
 *       seen (rc-board-check, 2026-12-21: a hold of 314 ms, 0 laps counted).
 */
class LapWatch
{
  public:
    /** @brief The marks between two reads that mean no lap */
    static constexpr std::uint32_t MARKS_WITHOUT_LAP = 2;

  public:
    /** @brief The DMA passed the half or the end of the buffer: from its interrupt */
    void onMark()
    {
        m_marks.fetch_add(1, std::memory_order_relaxed);
    }

    /**
     * @brief At a read: whether the DMA lapped the reader since the last read; counts again from
     *        zero
     * @return true when more than MARKS_WITHOUT_LAP marks came since the last read
     */
    [[nodiscard]] bool takeLapped()
    {
        return m_marks.exchange(0, std::memory_order_acq_rel) > MARKS_WITHOUT_LAP;
    }

  private:
    std::atomic<std::uint32_t> m_marks{0}; ///< The marks since the last read
};

} // namespace quadrille::uart::ring
