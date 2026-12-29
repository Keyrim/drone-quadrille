#pragma once

#include "datalink/models/frame.hpp"
#include "datalink/types/neighbour.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The frames that wait for the thread of datalink, first in first out, in a fixed number
 *        of places given by the program
 * @note Pure logic: no thread, no lock, no allocation. The caller holds the lock of the node.
 */
class FrameQueue
{
  public:
    /** @brief What push() did */
    enum class PushResult : std::uint8_t
    {
        OK,       ///< The frame waits in the queue
        FULL,     ///< No free place: the frame is dropped
        TOO_LARGE ///< The frame is longer than BLOCK_SIZE: dropped
    };

    /**
     * @brief Makes a queue of the places it is given, empty
     * @param frames The places
     */
    explicit FrameQueue(std::span<Frame> frames);

    /**
     * @brief Copies a frame at the end of the queue
     * @param from The neighbour it came from; unused for a frame to send
     * @param bytes The bytes of the frame
     * @param link The index of the link it came from; unused for a frame to send
     * @return OK, or why the frame is dropped
     */
    [[nodiscard]] PushResult push(Neighbour from,
                                  std::span<const std::uint8_t> bytes,
                                  std::uint8_t link = 0);

    /**
     * @brief Takes the frame at the head of the queue
     * @return The frame, or none when the queue is empty
     */
    [[nodiscard]] std::optional<Frame> pop();

    /** @brief Tell whether no frame waits @return true when pop() would take none */
    [[nodiscard]] bool isEmpty() const;

  private:
    std::span<Frame> m_frames;
    std::size_t m_head{0};
    std::size_t m_count{0};
};

} // namespace quadrille::datalink
