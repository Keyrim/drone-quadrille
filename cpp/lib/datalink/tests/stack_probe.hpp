#pragma once

#include "datalink/models/service_claim.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/services/abs_datalink_service.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <act_os/clock.hpp>

#include <atomic>
#include <cstdint>
#include <limits>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief A service of the board checks that measures the stack the thread of datalink leaves
 *        free: at each turn, it reads it with the function given, and keeps the least value
 *
 * It takes no message, and claims {RELIABLE_RECEIVER, 0}, an id of no message: one probe per
 * manager.
 *
 * @note Its function runs in the thread of datalink, with the lock held: it calls no component.
 *       On a board, a static of the program, never destroyed.
 */
class StackProbe final : public AbsDatalinkService
{
  public:
    /** @brief Reads the stack the calling thread left free at the least, in the unit of the
     *         board */
    using ReadFreeStack = std::uint32_t (*)();

    /**
     * @brief Link the probe in its manager
     * @param manager The manager, started; must outlive the probe
     * @param readFreeStack Reads the stack left free, in the thread of datalink
     */
    StackProbe(DatalinkManager &manager, ReadFreeStack readFreeStack)
        : m_manager(manager),
          m_readFreeStack(readFreeStack),
          m_link{.service = this, .claim = {.kind = ServiceKind::RELIABLE_RECEIVER, .messageId = 0}}
    {
        // A second probe is logged by the manager, and never called.
        static_cast<void>(manager.linkService(m_link));
    }

    /** @brief Unlink the probe */
    ~StackProbe()
    {
        m_manager.unlinkService(m_link);
    }

    StackProbe(const StackProbe &) = delete;
    StackProbe(StackProbe &&) = delete;
    StackProbe &operator=(const StackProbe &) = delete;
    StackProbe &operator=(StackProbe &&) = delete;

    /** @return The least stack left free, from any thread; the largest number before a turn */
    [[nodiscard]] std::uint32_t leastFree() const
    {
        return m_leastFree.load(std::memory_order_relaxed);
    }

    [[nodiscard]] bool onMessage(NodeId /*source*/,
                                 std::uint32_t /*messageId*/,
                                 std::span<const std::uint8_t> /*payload*/,
                                 act::os::Clock::time_point /*now*/) override
    {
        return false;
    }

    void onNodeAppeared(NodeId /*node*/, NodeType /*type*/) override
    {
    }

    void onNodeLost(NodeId /*node*/, NodeType /*type*/) override
    {
    }

    void onNodeForgotten(NodeId /*node*/) override
    {
    }

    void process(act::os::Clock::time_point /*now*/) override
    {
        // Written by the thread of datalink only.
        const std::uint32_t free = m_readFreeStack();
        if (free < m_leastFree.load(std::memory_order_relaxed))
        {
            m_leastFree.store(free, std::memory_order_relaxed);
        }
    }

  private:
    DatalinkManager &m_manager;
    const ReadFreeStack m_readFreeStack;
    ServiceLink m_link;
    std::atomic<std::uint32_t> m_leastFree{std::numeric_limits<std::uint32_t>::max()};
};

} // namespace quadrille::datalink
