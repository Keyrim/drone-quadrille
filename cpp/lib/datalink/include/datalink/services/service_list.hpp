#pragma once

#include "datalink/models/service_link.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The services linked in a manager of datalink, in the order of linking, and the calls
 *        made to each of them
 * @note Guarded by the lock of its manager, which holds it around each call. A service called may
 *       have the lock released meanwhile (AbsDatalinkServicePort::callUnlocked(), and
 *       AbsDatalinkServicePort::sendFromService() while a block goes to a link), and a service
 *       linked meanwhile: a walk reads the next link after each call, so it calls a service linked
 *       at the end during the walk too.
 * @note A link is not unlinked while a walk may call its service: a service is not destroyed
 *       while its manager runs.
 */
class ServiceList
{
  public:
    /** @brief Why link() did not link a service */
    enum class LinkResult : std::uint8_t
    {
        OK,     ///< Linked, at the end
        CLAIMED ///< A service of the same claim is linked: not linked, never called
    };

  public:
    /**
     * @brief Link a service at the end, unless its claim is linked
     * @param link The link of the service; kept by the list until unlink()
     * @return OK, or CLAIMED
     */
    [[nodiscard]] LinkResult link(ServiceLink &link);

    /**
     * @brief Unlink a service; nothing if it is not linked
     * @param link The link of the service
     */
    void unlink(ServiceLink &link);

    /**
     * @brief Offer a message to each service in the order of linking, until one takes it
     * @param source The node that sent it
     * @param messageId The id of the message
     * @param payload The encoded message
     * @param now The time it came
     * @return True when a service took it
     */
    [[nodiscard]] bool offer(NodeId source,
                             std::uint32_t messageId,
                             std::span<const std::uint8_t> payload,
                             time::TimePoint<time::SystemClock> now);

    /**
     * @brief Tell each service that a node appeared
     * @param node The node
     * @param type Its program
     */
    void tellAppeared(NodeId node, NodeType type);

    /**
     * @brief Tell each service that a node is lost
     * @param node The node
     * @param type Its program
     */
    void tellLost(NodeId node, NodeType type);

    /**
     * @brief Tell each service that a node is forgotten
     * @param node The node
     */
    void tellForgotten(NodeId node);

    /**
     * @brief Give each service its turn
     * @param now The time of the turn
     */
    void process(time::TimePoint<time::SystemClock> now);

  private:
    ServiceLink *m_first{nullptr};
};

} // namespace quadrille::datalink
