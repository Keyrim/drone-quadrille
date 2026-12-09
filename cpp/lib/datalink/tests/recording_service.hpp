#pragma once

#include "datalink/models/service_claim.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/services/abs_datalink_service.hpp"
#include "datalink/services/abs_datalink_service_port.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstddef>
#include <cstdint>
#include <format>
#include <functional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace quadrille::datalink
{

/**
 * @brief A service of the tests: linked in its manager with a claim, it takes the messages of the
 *        id of its claim, writes down every call, and runs at its next process() what the test
 *        gives it
 * @note Linked by its constructor, unlinked by its destructor, as a service of a component.
 */
class RecordingService final : public AbsDatalinkService
{
  public:
    /** @brief The id of the messages the service takes, unless its claim says another */
    static constexpr std::uint32_t MESSAGE_ID = 4;
    /** @brief The claim of the service, unless the test gives another */
    static constexpr ServiceClaim CLAIM{.kind = ServiceKind::RELIABLE_SENDER,
                                        .messageId = MESSAGE_ID};

    /** @brief What the next process() runs, in the thread of datalink, the lock held */
    using Action =
        std::function<void(AbsDatalinkServicePort &port, time::TimePoint<time::SystemClock> now)>;

    /**
     * @brief Constructor: links the service in the manager
     * @param manager The manager; must outlive the service
     * @param claim What the service claims; it takes the messages of its id
     */
    explicit RecordingService(DatalinkManager &manager, ServiceClaim claim = CLAIM)
        : m_manager(manager),
          m_link{.service = this, .claim = claim},
          linked(manager.linkService(m_link))
    {
    }

    /** @brief Unlinks the service */
    ~RecordingService()
    {
        m_manager.unlinkService(m_link);
    }

    RecordingService(const RecordingService &) = delete;
    RecordingService(RecordingService &&) = delete;
    RecordingService &operator=(const RecordingService &) = delete;
    RecordingService &operator=(RecordingService &&) = delete;

    /** @brief Writes the message down, "d1 4"; takes it if its id is the one of the claim */
    [[nodiscard]] bool onMessage(NodeId source,
                                 std::uint32_t messageId,
                                 std::span<const std::uint8_t> payload,
                                 time::TimePoint<time::SystemClock> /*now*/) override
    {
        messages.push_back(std::format("{:x} {}", source, messageId));
        payloads.emplace_back(payload.begin(), payload.end());
        return messageId == m_link.claim.messageId;
    }

    /** @brief Writes the node down, "appeared b1 backend" */
    void onNodeAppeared(NodeId node, NodeType type) override
    {
        nodes.push_back(std::format("appeared {:x} {}", node, nodeTypeName(type)));
    }

    /** @brief Writes the node down, "lost b1 backend" */
    void onNodeLost(NodeId node, NodeType type) override
    {
        nodes.push_back(std::format("lost {:x} {}", node, nodeTypeName(type)));
    }

    /** @brief Writes the node down, "forgotten b1" */
    void onNodeForgotten(NodeId node) override
    {
        nodes.push_back(std::format("forgotten {:x}", node));
    }

    /** @brief Counts the turn, and runs the action given, once */
    void process(time::TimePoint<time::SystemClock> now) override
    {
        ++processes;
        if (nextProcess)
        {
            const Action action = std::exchange(nextProcess, nullptr);
            action(m_manager, now);
        }
    }

    /**
     * @brief Get the link of the service in its manager
     * @return The link
     */
    ServiceLink &link()
    {
        return m_link;
    }

  private:
    DatalinkManager &m_manager;
    ServiceLink m_link;

  public:
    /** @brief What linkService() answered */
    DatalinkManager::LinkServiceResult linked;
    std::vector<std::string> messages;               ///< The messages offered, "d1 4", in order
    std::vector<std::vector<std::uint8_t>> payloads; ///< Their payloads, in order
    std::vector<std::string> nodes;                  ///< The node events, in order
    std::size_t processes{0};                        ///< The calls of process()
    Action nextProcess;                              ///< Run by the next process(), then cleared
};

} // namespace quadrille::datalink
