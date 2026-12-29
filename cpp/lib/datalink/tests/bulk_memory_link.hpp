#pragma once

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/abs_bulk_listener.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/bulk_codec.hpp"
#include "datalink/utilities/bulk_datagram.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::datalink
{

/**
 * @brief The bulk side of a link in memory between two nodes, for the tests: what is sent is given
 *        at once to the listener of the other end, in the thread of the sender
 */
class BulkMemoryLink final : public AbsBulkLink
{
  public:
    /**
     * @brief Constructor
     * @param self The address of this end, which the other end hears from
     */
    explicit BulkMemoryLink(Neighbour self)
        : m_self(self)
    {
    }

    /**
     * @brief Join two ends, in place of the ends they were joined to
     * @param first One end
     * @param second The other end
     */
    static void Connect(BulkMemoryLink &first, BulkMemoryLink &second)
    {
        first.m_peer = &second;
        second.m_peer = &first;
    }

    /** @brief Lose one of as many blocks and acknowledgements sent by this end; 0 for none */
    void loseEvery(std::size_t every)
    {
        m_loseEvery = every;
    }

    /**
     * @brief Lose one block each time this end sends it, until it is lost as many times
     * @param sequence The number of the block in its header
     * @param times How many times it is lost
     */
    void loseBlock(std::uint32_t sequence, std::size_t times)
    {
        m_lostSequence = sequence;
        m_timesToLose = times;
    }

    /** @brief Get how many times the block of loseBlock() is still to be lost */
    [[nodiscard]] std::size_t timesToLose() const
    {
        return m_timesToLose;
    }

    /** @brief Damage the payload of one of as many blocks sent by this end; 0 for none */
    void damageEvery(std::size_t every)
    {
        m_damageEvery = every;
    }

    /** @brief Lose all that is sent by this end, as a link cut, or join it again */
    void setDown(bool down)
    {
        m_isDown = down;
    }

    /** @brief Refuse what is sent, as a link whose buffers are full */
    void setRefusing(bool refusing)
    {
        m_isRefusing = refusing;
    }

    /** @brief Get how many blocks this end was given to send, those refused left out */
    [[nodiscard]] std::size_t blocksSent() const
    {
        return m_blocksSent;
    }

    /** @brief Get how many acknowledgements this end was given to send, those refused left out */
    [[nodiscard]] std::size_t acksSent() const
    {
        return m_acksSent;
    }

    void setBulkListener(AbsBulkListener *listener) override
    {
        m_listener = listener;
    }

    [[nodiscard]] AbsLink::SendResult sendBulk(Neighbour to,
                                               std::span<const std::uint8_t> block) override
    {
        if (m_isRefusing)
        {
            return AbsLink::SendResult::FAILED;
        }
        ++m_blocksSent;
        if (isBlockToLose(block))
        {
            --m_timesToLose;
            return AbsLink::SendResult::OK;
        }
        std::vector<std::uint8_t> sent(block.begin(), block.end());
        if (m_damageEvery != 0 && m_blocksSent % m_damageEvery == 0)
        {
            sent.back() ^= 1U;
        }
        give(to, sent);
        return AbsLink::SendResult::OK;
    }

    [[nodiscard]] AbsLink::SendResult sendBulkAck(Neighbour to,
                                                  std::span<const std::uint8_t> ack) override
    {
        if (m_isRefusing)
        {
            return AbsLink::SendResult::FAILED;
        }
        ++m_acksSent;
        give(to, ack);
        return AbsLink::SendResult::OK;
    }

  private:
    /** @brief Tell whether a block is the one of loseBlock(), still to be lost */
    [[nodiscard]] bool isBlockToLose(std::span<const std::uint8_t> block) const
    {
        const auto header = codec::decodeBulkHeader(block);
        return m_timesToLose != 0 && header.has_value() && header->sequence == m_lostSequence;
    }

    /** @brief Give a datagram to the other end, unless it is lost or not for it */
    void give(Neighbour to, std::span<const std::uint8_t> datagram)
    {
        ++m_sent;
        const bool isLost = m_isDown || (m_loseEvery != 0 && m_sent % m_loseEvery == 0);
        if (!isLost && m_peer != nullptr && m_peer->m_self == to)
        {
            framing::giveBulkDatagram(m_peer->m_listener, m_self, datagram);
        }
    }

  private:
    const Neighbour m_self;
    BulkMemoryLink *m_peer{nullptr};
    AbsBulkListener *m_listener{nullptr};
    bool m_isDown{false};
    bool m_isRefusing{false};
    std::size_t m_loseEvery{0};
    std::uint32_t m_lostSequence{0};
    std::size_t m_timesToLose{0};
    std::size_t m_damageEvery{0};
    std::size_t m_sent{0};
    std::size_t m_blocksSent{0};
    std::size_t m_acksSent{0};
};

} // namespace quadrille::datalink
