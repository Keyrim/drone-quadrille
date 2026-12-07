#pragma once

#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

namespace quadrille::datalink
{

/** @brief Where a message goes: one node, or every node of a type */
class Destination
{
  public:
    /**
     * @brief A message for one node
     * @param node The identity of the node
     * @return The destination
     */
    [[nodiscard]] static Destination ToNode(NodeId node);

    /**
     * @brief A message for every node of a type
     * @param type The type of the nodes
     * @return The destination
     */
    [[nodiscard]] static Destination EveryNodeOf(NodeType type);

    /** @return True for one node, false for every node of a type */
    [[nodiscard]] bool isNode() const;

    /** @return The node; valid when isNode() */
    [[nodiscard]] NodeId node() const;

    /** @return The type; valid when !isNode() */
    [[nodiscard]] NodeType type() const;

    /**
     * @brief Compare two destinations
     * @return True when both go to the same node, or to the same type
     */
    bool operator==(const Destination &) const = default;

  private:
    bool m_isNode{true};
    NodeId m_node{};
    NodeType m_type{};
};

} // namespace quadrille::datalink
