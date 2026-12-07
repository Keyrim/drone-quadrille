#pragma once

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief A link in memory between two nodes, for the tests and the checks on the boards: a block
 *        sent is given at once to the listener of the other end, in the thread of the sender
 * @note No GoogleTest and no allocation: the checks on the boards use it. Connected at start-up;
 *       setDown() and dropNext() may be called from any thread.
 * @note The listener is called from inside send(): it queues the block, and the caller gives it to
 *       its layer later, as the thread of datalink does (BlockInbox).
 */
class MemoryLink : public AbsLink
{
  public:
    /**
     * @brief Constructor
     * @param self The address of this end, which the other end hears the blocks from
     * @param fixedNeighbour The neighbour reached before any is heard; none to only answer
     */
    MemoryLink(Neighbour self, std::optional<Neighbour> fixedNeighbour)
        : m_self(self),
          m_fixedNeighbour(fixedNeighbour)
    {
    }

    /** @brief Disconnect from the other end */
    ~MemoryLink() override
    {
        detach();
    }

    MemoryLink(const MemoryLink &) = delete;
    MemoryLink(MemoryLink &&) = delete;
    MemoryLink &operator=(const MemoryLink &) = delete;
    MemoryLink &operator=(MemoryLink &&) = delete;

    /**
     * @brief Join two ends, in place of the ends they were joined to
     * @note The ends they were joined to are detached: they hear nothing more from these two, and
     *       none reads a destroyed end.
     * @param first One end
     * @param second The other end
     */
    static void Connect(MemoryLink &first, MemoryLink &second)
    {
        first.detach();
        second.detach();
        first.m_peer = &second;
        second.m_peer = &first;
    }

    [[nodiscard]] StartResult start(AbsLinkListener &listener) override
    {
        m_listener = &listener;
        return StartResult::OK;
    }

    void stop() override
    {
        m_listener = nullptr;
    }

    /**
     * @brief Give the block to the other end, when it has the address `to` and listens
     * @note Counted by countSent() even when it is lost.
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> block) override
    {
        const std::uint8_t kind = block.empty() ? 0 : block.front();
        ++m_sent.at(kind);
        if (m_down.load())
        {
            return SendResult::OK;
        }
        if (kind == m_dropKind.load())
        {
            std::size_t toDrop = m_toDrop.load();
            while (toDrop > 0)
            {
                if (m_toDrop.compare_exchange_weak(toDrop, toDrop - 1))
                {
                    return SendResult::OK;
                }
            }
        }
        if (m_peer != nullptr && m_peer->m_self == to && m_peer->m_listener != nullptr)
        {
            m_peer->m_listener->onFrame(m_self, block);
        }
        return SendResult::OK;
    }

    [[nodiscard]] std::optional<Neighbour> fixedNeighbour() const override
    {
        return m_fixedNeighbour;
    }

    /** @brief A link in memory drops nothing before it gives a block: all zeros */
    [[nodiscard]] TransportCounters counters() const override
    {
        return TransportCounters{};
    }

    /**
     * @brief Lose every block sent while down
     * @param down True to lose them, false to send them again
     */
    void setDown(bool down)
    {
        m_down.store(down);
    }

    /**
     * @brief Lose the next blocks sent of one kind; the blocks of the other kinds go through
     * @param count How many
     * @param kind Their kind, the first byte of the block
     */
    void dropNext(std::size_t count, LinkKind kind)
    {
        m_toDrop.store(0);
        m_dropKind.store(static_cast<std::uint8_t>(kind));
        m_toDrop.store(count);
    }

    /**
     * @brief Give a block to the listener of this end, as if a neighbour sent it
     * @param from The neighbour it comes from
     * @param block Any bytes
     */
    void inject(Neighbour from, std::span<const std::uint8_t> block)
    {
        if (m_listener != nullptr)
        {
            m_listener->onFrame(from, block);
        }
    }

    /**
     * @brief Count the blocks sent of a kind, lost or not
     * @param kind The kind, the first byte of the block
     * @return The count since the link was made
     */
    [[nodiscard]] std::size_t countSent(LinkKind kind) const
    {
        return m_sent.at(static_cast<std::uint8_t>(kind));
    }

  private:
    /** @brief Leave the other end, if it is still joined to this one */
    void detach()
    {
        if (m_peer != nullptr && m_peer->m_peer == this)
        {
            m_peer->m_peer = nullptr;
        }
        m_peer = nullptr;
    }

    /** @brief One count per value of the first byte of a block; an empty block counts as 0 */
    static constexpr std::size_t KINDS = 256;

    Neighbour m_self;
    std::optional<Neighbour> m_fixedNeighbour;
    MemoryLink *m_peer{nullptr};
    AbsLinkListener *m_listener{nullptr};
    std::atomic<bool> m_down{false};
    std::atomic<std::size_t> m_toDrop{0};
    std::atomic<std::uint8_t> m_dropKind{0};
    std::array<std::size_t, KINDS> m_sent{};
};

} // namespace quadrille::datalink
