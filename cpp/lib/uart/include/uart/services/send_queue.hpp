#pragma once

#include "uart/services/byte_ring.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::uart
{

/**
 * @brief What a port has to send, in order: bytes copied in a ring, and runs of bytes left in place
 *        in the memory of their owner
 *
 * It is pure logic with no lock: its owner guards it. The port sends run() after run(), and drops
 * each with runSent() once it is sent.
 */
class SendQueue
{
  public:
    /** @brief The runs left in place it holds at once */
    static constexpr std::size_t MAX_IN_PLACE = 16;

  public:
    /**
     * @brief Makes an empty queue
     * @param ring The bytes of the ring; they must outlive it
     */
    explicit SendQueue(std::span<std::uint8_t> ring);

    /**
     * @brief Copies bytes behind what is queued, all or none
     * @param bytes The bytes
     * @return true if they are all queued, false if the ring has no room for them
     */
    [[nodiscard]] bool push(std::span<const std::uint8_t> bytes);

    /**
     * @brief Queues bytes behind what is queued, all or none: a head copied in the ring, then a run
     *        left in place
     * @param head The bytes copied, which go first; may be empty
     * @param run The bytes left in place, not empty: they must stay where they are until they are
     *            sent. Written meanwhile, they are sent as they then are.
     * @return true if both are queued, false if the ring has no room for the head, or
     *         MAX_IN_PLACE runs are held
     */
    [[nodiscard]] bool pushInPlace(std::span<const std::uint8_t> head,
                                   std::span<const std::uint8_t> run);

    /**
     * @brief Tells the next bytes to send
     * @return The oldest run of bytes, contiguous; empty when nothing is queued
     */
    [[nodiscard]] std::span<const std::uint8_t> run() const;

    /**
     * @brief Drops the run that run() told, once it is sent
     * @param size The size of the run when it was told: bytes queued since may have made the next
     *             run longer
     */
    void runSent(std::size_t size);

    /** @brief Drops everything */
    void clear();

  private:
    /** @brief A run left in place */
    struct InPlace
    {
        std::span<const std::uint8_t> bytes; ///< Where it is
        std::uint32_t after{};               ///< The bytes ever copied in the ring before it
    };

    /** @brief Tells whether the next run is the oldest left in place: every byte copied before it
     *         is sent */
    [[nodiscard]] bool isInPlaceNext() const;

  private:
    ByteRing m_ring;
    std::array<InPlace, MAX_IN_PLACE> m_inPlace{};
    std::size_t m_firstInPlace{0}; ///< The oldest of m_inPlace
    std::size_t m_inPlaceCount{0};
    std::uint32_t m_pushed{0}; ///< The bytes ever copied in the ring, modulo 2^32
    std::uint32_t m_sent{0};   ///< The bytes of the ring ever sent, modulo 2^32
};

} // namespace quadrille::uart
