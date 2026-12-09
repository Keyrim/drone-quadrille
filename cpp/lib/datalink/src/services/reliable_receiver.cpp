#include "datalink/services/reliable_receiver.hpp"

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_receive_state.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/models/service_claim.hpp"
#include "datalink/services/abs_datalink_service_port.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/reliable_receive_streams.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <pb.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <array>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

static_assert(datalink_ReliableAck_size <= PAYLOAD_SIZE,
              "an acknowledgement of the reliable delivery must fit the payload of an envelope");

ReliableReceiver::ReliableReceiver(DatalinkManager &manager,
                                   std::uint32_t messageId,
                                   void *owner,
                                   Deliver deliver,
                                   std::span<ReliableReceiveState> streams)
    : m_manager(manager),
      m_port(manager),
      m_owner(owner),
      m_deliver(deliver),
      m_streams(streams),
      m_link{.service = this,
             .claim = {.kind = ServiceKind::RELIABLE_RECEIVER, .messageId = messageId},
             .next = nullptr},
      // Made in its place, as a member of its owner: the manager keeps the address of its link.
      m_linked(manager.linkService(m_link) == DatalinkManager::LinkServiceResult::OK)
{
}

ReliableReceiver::~ReliableReceiver()
{
    if (m_linked)
    {
        m_manager.unlinkService(m_link);
    }
}

bool ReliableReceiver::isLinked() const
{
    return m_linked;
}

ReliableCounters ReliableReceiver::counters() const
{
    struct Read
    {
        const ReliableReceiveStreams *streams{};
        ReliableCounters counters{};
    } read{.streams = &m_streams, .counters = {}};
    m_port.runLocked(&read, [](void *context) {
        Read &each = *static_cast<Read *>(context);
        each.counters = each.streams->counters();
    });
    return read.counters;
}

bool ReliableReceiver::onMessage(NodeId source,
                                 std::uint32_t messageId,
                                 std::span<const std::uint8_t> payload,
                                 time::TimePoint<time::SystemClock> now)
{
    if (messageId != RELIABLE_RECORD_ID)
    {
        return false;
    }
    datalink_ReliableRecord message = datalink_ReliableRecord_init_zero;
    pb_istream_t stream = pb_istream_from_buffer(payload.data(), payload.size());
    if (!pb_decode(&stream, datalink_ReliableRecord_fields, &message))
    {
        // Of no type: no other service could read it. Counted, not logged: anything that reaches
        // a link could flood the logs.
        m_port.countMalformed();
        return true;
    }
    if (message.message_id != m_link.claim.messageId)
    {
        return false; // for another receiver
    }
    // The payload is in this copy of the record, which outlives the call of the method.
    const ReliableRecordView record{
        .senderStart = message.sender_start,
        .number = message.number,
        .oldestHeld = message.oldest_held,
        .messageId = message.message_id,
        .payload = std::span(message.payload.bytes).first(message.payload.size),
    };
    switch (m_streams.accept(source, record))
    {
        case ReliableReceiveStreams::Accept::DELIVER:
            break;
        case ReliableReceiveStreams::Accept::DUPLICATE:
            m_streams.markDuplicate(source, record, now);
            return true;
        case ReliableReceiveStreams::Accept::TOO_FAR:
        case ReliableReceiveStreams::Accept::NO_PLACE:
            return true; // counted: it comes again
    }

    struct Call
    {
        void *owner{};
        Deliver deliver{};
        NodeId source{};
        std::span<const std::uint8_t> payload;
        DeliverResult delivered{};
    } call{.owner = m_owner,
           .deliver = m_deliver,
           .source = source,
           .payload = record.payload,
           .delivered = DeliverResult::OK};
    m_port.callUnlocked(&call, [](void *context) {
        Call &each = *static_cast<Call *>(context);
        each.delivered = each.deliver(each.owner, each.source, each.payload);
    });
    // The streams are written by this thread only: markTaken() finds the stream of the record
    // again, as it is.
    if (call.delivered == DeliverResult::MALFORMED)
    {
        // Counted, not logged: anything that reaches a link could flood the logs.
        m_port.countMalformed();
    }
    // A record that does not decode is taken all the same: it would never decode.
    if (call.delivered != DeliverResult::NO_ROOM)
    {
        m_streams.markTaken(source, record, now);
    }
    return true;
}

void ReliableReceiver::onNodeAppeared(NodeId /*node*/, NodeType /*type*/)
{
    // A sender heard again goes on in its stream.
}

void ReliableReceiver::onNodeLost(NodeId /*node*/, NodeType /*type*/)
{
    // Its streams are kept: a record taken whose ack was lost would be delivered twice.
}

void ReliableReceiver::onNodeForgotten(NodeId node)
{
    // Its records start again at the oldest it holds, if it comes back.
    m_streams.forget(node);
}

void ReliableReceiver::process(time::TimePoint<time::SystemClock> now)
{
    // The lock is released while an ack goes to a link; the streams are written by this thread
    // only, so the walk goes on unchanged.
    m_streams.process(now,
                      [this, now](NodeId source,
                                  std::uint32_t senderStart,
                                  std::uint32_t messageId,
                                  std::uint32_t upTo,
                                  std::uint64_t above) {
                          sendAck(source, senderStart, messageId, upTo, above, now);
                      });
}

void ReliableReceiver::sendAck(NodeId source,
                               std::uint32_t senderStart,
                               std::uint32_t messageId,
                               std::uint32_t upTo,
                               std::uint64_t above,
                               time::TimePoint<time::SystemClock> now)
{
    datalink_ReliableAck ack = datalink_ReliableAck_init_zero;
    ack.sender_start = senderStart;
    ack.message_id = messageId;
    ack.up_to = upTo;
    ack.above = above;
    std::array<std::uint8_t, PAYLOAD_SIZE> bytes{};
    pb_ostream_t stream = pb_ostream_from_buffer(bytes.data(), bytes.size());
    // Always fits: datalink_ReliableAck_size <= PAYLOAD_SIZE.
    if (!pb_encode(&stream, datalink_ReliableAck_fields, &ack))
    {
        return;
    }
    // An acknowledgement lost is sent again at the next record of its stream, a duplicate.
    static_cast<void>(m_port.sendFromService(Destination::ToNode(source),
                                             RELIABLE_ACK_ID,
                                             Delivery::ACKED,
                                             std::span(bytes).first(stream.bytes_written),
                                             now));
}

} // namespace quadrille::datalink
