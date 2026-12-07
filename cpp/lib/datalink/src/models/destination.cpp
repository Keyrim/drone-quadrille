#include "datalink/models/destination.hpp"

#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

namespace quadrille::datalink
{

Destination Destination::ToNode(NodeId node)
{
    Destination destination;
    destination.m_isNode = true;
    destination.m_node = node;
    return destination;
}

Destination Destination::EveryNodeOf(NodeType type)
{
    Destination destination;
    destination.m_isNode = false;
    destination.m_type = type;
    return destination;
}

bool Destination::isNode() const
{
    return m_isNode;
}

NodeId Destination::node() const
{
    return m_node;
}

NodeType Destination::type() const
{
    return m_type;
}

} // namespace quadrille::datalink
