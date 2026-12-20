#pragma once

#include "datalink/models/frame.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/frame_queue.hpp"
#include "datalink/types/neighbour.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The listener of a link in the tests: it queues the blocks the link gives, and gives them
 *        to a layer later, one at a time, as the thread of datalink does with its FrameQueue
 *
 * A layer is not reentrant: a block a link gives from inside a send() of a layer must not reach
 * a layer in the same call. The tests give the queued blocks with deliverOne(), between the calls
 * of the layers.
 * @note No GoogleTest and no allocation: the checks on the boards may use it.
 */
class BlockInbox final : public AbsLinkListener
{
  public:
    /** @brief The most blocks queued at once; a block over it is dropped and counted */
    static constexpr std::size_t CAPACITY = 64;

    BlockInbox() = default;
    ~BlockInbox() = default;
    BlockInbox(const BlockInbox &) = delete;
    BlockInbox(BlockInbox &&) = delete;
    BlockInbox &operator=(const BlockInbox &) = delete;
    BlockInbox &operator=(BlockInbox &&) = delete;

    /** @brief Queues the block */
    void onFrame(Neighbour from, std::span<const std::uint8_t> frame) override
    {
        if (m_queue.push(from, frame) != FrameQueue::PushResult::OK)
        {
            ++m_dropped;
        }
    }

    /** @brief Nothing: the links of the tests give their blocks from inside a send */
    void onReceiveDue() override
    {
    }

    /**
     * @brief Gives the oldest block queued, if any
     * @tparam TDeliver A callable taking a Neighbour and a std::span<const std::uint8_t>
     * @param deliver Called with the block and the neighbour it came from; it may send, and the
     *        blocks it sends are queued in the inboxes
     * @return True when a block was given, false when none was queued
     */
    template <class TDeliver>
    bool deliverOne(TDeliver deliver)
    {
        const std::optional<Frame> frame = m_queue.pop();
        if (!frame.has_value())
        {
            return false;
        }
        m_current = *frame;
        deliver(m_current.from,
                std::span<const std::uint8_t>(m_current.bytes).first(m_current.size));
        return true;
    }

    /** @brief Drops every block queued */
    void clear()
    {
        while (m_queue.pop().has_value())
        {
        }
    }

    /**
     * @brief Get the blocks dropped because the queue was full
     * @return The count since the inbox was made
     */
    [[nodiscard]] std::size_t dropped() const
    {
        return m_dropped;
    }

  private:
    std::array<Frame, CAPACITY> m_frames{};
    FrameQueue m_queue{m_frames};
    Frame m_current{}; ///< The block being given, kept while deliver() runs
    std::size_t m_dropped{0};
};

} // namespace quadrille::datalink
