#pragma once

#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief What runs above the node layer, in the thread of datalink: a helper of communication
 *        that components hold as a member
 *
 * A service links itself in its manager with DatalinkManager::linkService(), and is served by the
 * manager through AbsDatalinkServicePort. The manager offers it the messages of the ids reserved
 * to datalink, tells it of the nodes, and gives it a turn of its thread.
 *
 * @note Every method is called in the thread of datalink, with the lock of datalink held: a
 *       service calls a component only through AbsDatalinkServicePort::callUnlocked().
 * @note Writing a log is calling a component: a service logs only in a call of callUnlocked().
 *       A sink of the logs may send to another node through a service, with runLocked(), which
 *       would wait forever on the lock, not recursive, held by the thread.
 * @note The lock is released, and taken back, in two calls of the port: callUnlocked(), around
 *       its call, and sendFromService(), while a block goes to a link. Across either, other
 *       threads may have changed what they write under the lock: the own state of the service
 *       through runLocked(), and the services linked.
 */
class AbsDatalinkService
{
  public:
    /**
     * @brief A message of an id reserved to datalink, other than the announcement, came for this
     *        node
     * @note Offered to each service in the order they were linked, until one takes it; one that
     *       no service takes is counted in DatalinkCounters::notTaken, and dropped.
     * @param source The node that sent it
     * @param messageId The id of the message
     * @param payload The encoded message; valid only during the call
     * @param now The time it came
     * @return True when the service took it: it is offered to no other service
     */
    [[nodiscard]] virtual bool onMessage(NodeId source,
                                         std::uint32_t messageId,
                                         std::span<const std::uint8_t> payload,
                                         time::TimePoint<time::SystemClock> now) = 0;

    /**
     * @brief A node is heard: new, heard again after it was lost, or started again
     * @note Told after the node watches.
     * @param node The node
     * @param type Its program
     */
    virtual void onNodeAppeared(NodeId node, NodeType type) = 0;

    /**
     * @brief A node heard is lost: silent for LOST_AFTER, its route down, or started again
     * @note Told after the node watches. A node started again is told lost, then appeared.
     * @param node The node
     * @param type Its program
     */
    virtual void onNodeLost(NodeId node, NodeType type) = 0;

    /**
     * @brief A node lost is forgotten: its place in the table went to a new node
     * @param node The node
     */
    virtual void onNodeForgotten(NodeId node) = 0;

    /**
     * @brief Do the work of a turn of the thread; called once per turn, after the messages sent
     *        are given to the node layer, before process() of each layer
     * @param now The time of the turn
     */
    virtual void process(time::TimePoint<time::SystemClock> now) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsDatalinkService() = default;
};

} // namespace quadrille::datalink
