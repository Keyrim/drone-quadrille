#include "datalink/services/message_watch.hpp"
#include "datalink/services/datalink_manager.hpp"

#include <cstdint>

namespace quadrille::datalink
{

MessageWatch::MessageWatch(DatalinkManager &manager,
                           std::uint32_t messageId,
                           void *owner,
                           Deliver deliver)
    : m_messageId(messageId),
      m_owner(owner),
      m_deliver(deliver)
{
    // Made in its place, as a member of its owner: the manager keeps this address.
    manager.linkWatch(*this);
}

MessageWatch::~MessageWatch()
{
    if (m_manager != nullptr)
    {
        m_manager->unlinkWatch(*this);
    }
}

} // namespace quadrille::datalink
