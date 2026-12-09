#pragma once

#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief What a node layer tells the layer above: the messages for this node, and the nodes that
 *        come and go
 * @note Called from the call of the node layer that found it, in the thread that called it. The
 *       listener may call NodeLayer::send() and NodeLayer::hasRoomTowards().
 */
class AbsNodeLayerListener
{
  public:
    /**
     * @brief A message for this node came, from a node heard
     * @param source The node that sent it
     * @param messageId The id of the message
     * @param payload The encoded message; valid only during the call
     * @param now The time it came
     */
    virtual void onMessage(NodeId source,
                           std::uint32_t messageId,
                           std::span<const std::uint8_t> payload,
                           time::TimePoint<time::SystemClock> now) = 0;

    /**
     * @brief A node is heard: new, heard again after it was lost, or started again
     * @param node The node
     * @param type Its program
     */
    virtual void onAppeared(NodeId node, NodeType type) = 0;

    /**
     * @brief A node heard is lost: silent for LOST_AFTER, its route down, or started again
     * @note A node started again is told lost, then appeared.
     * @param node The node
     * @param type Its program
     */
    virtual void onLost(NodeId node, NodeType type) = 0;

    /**
     * @brief A node lost is forgotten: its place in the table went to a new node
     * @param node The node
     */
    virtual void onForgotten(NodeId node) = 0;

    /**
     * @brief The announcement of a new node is ignored: the table has no place for it; told at
     *        each of its announcements
     * @param ignored The node
     */
    virtual void onTableFull(NodeId ignored) = 0;

    /**
     * @brief A neighbour greeted with another version of the protocol, as its link layer told it
     * @param link The index of the link layer
     * @param neighbour The neighbour
     * @param version The version it greeted with
     */
    virtual void onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version) = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsNodeLayerListener() = default;
};

} // namespace quadrille::datalink
