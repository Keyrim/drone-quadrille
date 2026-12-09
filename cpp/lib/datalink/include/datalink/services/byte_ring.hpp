#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief A ring of bytes over a buffer of its owner: whole runs of bytes go in at the tail, and
 *        come out in order from the head
 *
 * It is pure logic with no lock: its owner guards it. The send ring of a UART link is one: the link
 * pushes whole frames, and the transmit DMA reads oldest(), then consume()s what it sent.
 */
class ByteRing
{
  public:
    /**
     * @brief Makes an empty ring
     * @param buffer The bytes of the ring; they must outlive it
     */
    explicit ByteRing(std::span<std::uint8_t> buffer);

    /**
     * @brief Puts bytes at the tail, all or none
     * @param bytes The bytes to put
     * @return true if they are all held now, false if there was no room for all of them and none
     *         was put
     */
    [[nodiscard]] bool push(std::span<const std::uint8_t> bytes);

    /**
     * @brief Tells the oldest bytes held, in one run
     * @return The oldest bytes, up to the end of the buffer at most: when the held bytes wrap, the
     *         others come after consume() of this run; empty when nothing is held
     */
    [[nodiscard]] std::span<const std::uint8_t> oldest() const;

    /**
     * @brief Drops the oldest bytes
     * @param count How many; more than size() drops all
     */
    void consume(std::size_t count);

    /** @return How many bytes are held */
    [[nodiscard]] std::size_t size() const;

    /** @return How many bytes more a push can take */
    [[nodiscard]] std::size_t room() const;

  private:
    std::span<std::uint8_t> m_buffer;
    std::size_t m_head{0};  ///< Index of the oldest byte
    std::size_t m_count{0}; ///< Bytes held
};

} // namespace quadrille::datalink
