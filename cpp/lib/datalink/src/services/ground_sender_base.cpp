#include "datalink/services/ground_sender_base.hpp"
#include "datalink/models/reliable_record_slot.hpp"
#include "datalink/services/datalink_manager.hpp"

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

GroundSenderBase::GroundSenderBase(DatalinkManager &manager,
                                   std::uint32_t messageId,
                                   std::span<ReliableRecordSlot> slots)
    : m_manager(manager),
      m_stream(messageId, manager.self().start, slots)
{
    // Made in its place, as a member of its owner: the manager keeps this address.
    m_manager.linkSender(*this);
}

GroundSenderBase::~GroundSenderBase()
{
    m_manager.unlinkSender(*this);
}

GroundSendResult GroundSenderBase::push(std::span<const std::uint8_t> payload)
{
    return m_manager.pushGround(*this, payload);
}

} // namespace quadrille::datalink
