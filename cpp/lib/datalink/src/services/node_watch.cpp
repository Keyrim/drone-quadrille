#include "datalink/services/node_watch.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_type.hpp"

namespace quadrille::datalink
{

NodeWatch::NodeWatch(
    DatalinkManager &manager, NodeType type, void *owner, Notify onAppeared, Notify onLost)
    : m_manager(manager),
      m_type(type),
      m_owner(owner),
      m_onAppeared(onAppeared),
      m_onLost(onLost)
{
    // Made in its place, as a member of its owner: the manager keeps this address.
    m_manager.linkWatch(*this);
}

NodeWatch::~NodeWatch()
{
    m_manager.unlinkWatch(*this);
}

} // namespace quadrille::datalink
