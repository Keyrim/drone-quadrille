#include "datalink/services/reliable_sender_base.hpp"

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/reliable_record_view.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/models/service_claim.hpp"
#include "datalink/services/abs_datalink_service_port.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/node_layer.hpp"
#include "datalink/services/reliable_stream.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <pb.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

namespace
{

    /** @brief Gives each stream its share of the places, closed; returns the streams */
    std::span<ReliableStream> bindStreams(ReliableSenderStorage storage,
                                          std::uint32_t messageId,
                                          std::uint32_t ownStart)
    {
        const std::size_t perStream =
            storage.streams.empty() ? 0 : storage.slots.size() / storage.streams.size();
        for (std::size_t i = 0; i < storage.streams.size(); ++i)
        {
            storage.streams[i].bind(messageId,
                                    ownStart,
                                    storage.slots.subspan(i * perStream, perStream));
        }
        return storage.streams;
    }

} // namespace

ReliableSenderBase::ReliableSenderBase(DatalinkManager &manager,
                                       std::uint32_t messageId,
                                       ReliableSenderStorage storage)
    : m_manager(manager),
      m_port(manager),
      m_streams(bindStreams(storage, messageId, manager.self().start)),
      m_link{.service = this,
             .claim = {.kind = ServiceKind::RELIABLE_SENDER, .messageId = messageId},
             .next = nullptr}
{
}

ReliableSenderBase::~ReliableSenderBase()
{
    unlink();
}

void ReliableSenderBase::link()
{
    // Made in its place, as a member of its owner: the manager keeps the address of its link.
    m_linked = m_manager.linkService(m_link) == DatalinkManager::LinkServiceResult::OK;
}

void ReliableSenderBase::unlink()
{
    if (m_linked)
    {
        m_manager.unlinkService(m_link);
        m_linked = false;
    }
}

bool ReliableSenderBase::isLinked() const
{
    return m_linked;
}

ReliableCounters ReliableSenderBase::counters() const
{
    struct Read
    {
        const ReliableCounters *counters{};
        ReliableCounters read{};
    } read{.counters = &m_counters, .read = {}};
    m_port.runLocked(&read, [](void *context) {
        Read &each = *static_cast<Read *>(context);
        each.read = *each.counters;
    });
    return read.read;
}

std::uint32_t ReliableSenderBase::held() const
{
    struct Read
    {
        std::span<const ReliableStream> streams;
        std::uint32_t held{0};
    } read{.streams = m_streams, .held = 0};
    m_port.runLocked(&read, [](void *context) {
        Read &each = *static_cast<Read *>(context);
        for (const ReliableStream &stream : each.streams)
        {
            each.held += stream.held();
        }
    });
    return read.held;
}

ReliableSendResult ReliableSenderBase::pushTo(NodeId destination,
                                              std::span<const std::uint8_t> payload)
{
    if (!m_linked)
    {
        return ReliableSendResult::NOT_LINKED;
    }
    struct Push
    {
        ReliableSenderBase *sender{};
        NodeId destination{};
        std::span<const std::uint8_t> payload;
        ReliableSendResult result{};
    } push{.sender = this,
           .destination = destination,
           .payload = payload,
           .result = ReliableSendResult::OK};
    m_port.runLocked(&push, [](void *context) {
        Push &each = *static_cast<Push *>(context);
        each.result = each.sender->pushToLockHeld(each.destination, each.payload);
    });
    return push.result;
}

ReliableStream *ReliableSenderBase::streamOf(NodeId target)
{
    for (ReliableStream &stream : m_streams)
    {
        if (stream.isOpen() && stream.target() == target)
        {
            return &stream;
        }
    }
    return nullptr;
}

ReliableStream *ReliableSenderBase::openStream(std::optional<NodeId> target)
{
    for (ReliableStream &stream : m_streams)
    {
        if (!stream.isOpen())
        {
            stream.open(target, m_highWater);
            return &stream;
        }
    }
    return nullptr;
}

ReliableSendResult ReliableSenderBase::pushInto(ReliableStream &stream,
                                                std::span<const std::uint8_t> payload)
{
    switch (stream.push(payload))
    {
        case ReliableStream::PushResult::OK:
            m_highWater = std::max(m_highWater, stream.nextNumber());
            return ReliableSendResult::OK;
        case ReliableStream::PushResult::TOO_LARGE:
            return ReliableSendResult::TOO_LARGE;
        case ReliableStream::PushResult::FULL:
            break;
    }
    ++m_counters.refusedFull;
    return ReliableSendResult::FULL;
}

void ReliableSenderBase::onTargetForgotten(ReliableStream &stream)
{
    m_counters.droppedForgotten += stream.close();
}

void ReliableSenderBase::countNoStream()
{
    ++m_counters.refusedNoStream;
}

AbsDatalinkServicePort &ReliableSenderBase::port()
{
    return m_port;
}

bool ReliableSenderBase::onMessage(NodeId source,
                                   std::uint32_t messageId,
                                   std::span<const std::uint8_t> payload,
                                   time::TimePoint<time::SystemClock> /*now*/)
{
    if (messageId != RELIABLE_ACK_ID)
    {
        return false;
    }
    datalink_ReliableAck ack = datalink_ReliableAck_init_zero;
    pb_istream_t stream = pb_istream_from_buffer(payload.data(), payload.size());
    if (!pb_decode(&stream, datalink_ReliableAck_fields, &ack))
    {
        // Of no type: no other service could read it. Counted, not logged: anything that reaches
        // a link could flood the logs.
        m_port.countMalformed();
        return true;
    }
    if (ack.message_id != m_link.claim.messageId)
    {
        return false; // for another sender
    }
    ReliableStream *target = streamOf(source);
    if (target == nullptr)
    {
        return false; // from a node this sender does not send to
    }
    // An acknowledgement for another start of this node is stale: it frees nothing, and is taken,
    // since no other service sends this type to this node.
    target->onAck(ack.sender_start, ack.up_to, ack.above);
    return true;
}

void ReliableSenderBase::onNodeAppeared(NodeId node, NodeType /*type*/)
{
    // New, heard again, or restarted with the same identity: every record held goes at once.
    ReliableStream *stream = streamOf(node);
    if (stream != nullptr)
    {
        stream->onTargetAppeared();
    }
}

void ReliableSenderBase::onNodeLost(NodeId /*node*/, NodeType /*type*/)
{
    // Its stream keeps every record: process() sends none while its target is not heard.
}

void ReliableSenderBase::onNodeForgotten(NodeId node)
{
    ReliableStream *stream = streamOf(node);
    if (stream != nullptr)
    {
        onTargetForgotten(*stream);
    }
}

void ReliableSenderBase::process(time::TimePoint<time::SystemClock> now)
{
    // The lock is released while a record goes to a link: a pushTo() of another thread may then
    // keep a record past the newest of a stream, in a place no record held uses, or open a stream
    // closed. Each stream is read again as the walk reaches it; only this thread closes a stream
    // or changes its target, and the table of the nodes does not change.
    for (ReliableStream &stream : m_streams)
    {
        const std::optional<NodeId> target = stream.target();
        if (!stream.isOpen() || !target.has_value())
        {
            continue;
        }
        stream.process(now,
                       m_port.isHeard(*target),
                       [this, node = *target, now](const ReliableRecordView &record) {
                           return sendRecord(node, record, now);
                       });
    }
}

ReliableSendResult ReliableSenderBase::pushToLockHeld(NodeId destination,
                                                      std::span<const std::uint8_t> payload)
{
    if (payload.size() > RELIABLE_PAYLOAD_SIZE)
    {
        return ReliableSendResult::TOO_LARGE;
    }
    // A stream opened for a node not in the table could never be freed: its forgetting is never
    // told.
    if (!m_port.isKnownLockHeld(destination))
    {
        ++m_counters.refusedUnknownNode;
        return ReliableSendResult::UNKNOWN_NODE;
    }
    ReliableStream *stream = streamOf(destination);
    if (stream == nullptr)
    {
        stream = openStream(destination);
    }
    if (stream == nullptr)
    {
        countNoStream();
        return ReliableSendResult::NO_STREAM;
    }
    return pushInto(*stream, payload);
}

bool ReliableSenderBase::sendRecord(NodeId target,
                                    const ReliableRecordView &record,
                                    time::TimePoint<time::SystemClock> now)
{
    // Only into the room of the first hop: a backlog drains at its pace, and is not dropped by a
    // full window.
    if (!m_port.hasRoomTowards(target))
    {
        return false;
    }
    datalink_ReliableRecord message = datalink_ReliableRecord_init_zero;
    message.sender_start = record.senderStart;
    message.number = record.number;
    message.oldest_held = record.oldestHeld;
    message.message_id = record.messageId;
    message.payload.size = static_cast<pb_size_t>(record.payload.size());
    std::ranges::copy(record.payload, std::span(message.payload.bytes).begin());

    std::array<std::uint8_t, PAYLOAD_SIZE> bytes{};
    pb_ostream_t stream = pb_ostream_from_buffer(bytes.data(), bytes.size());
    // Always fits: datalink_ReliableRecord_size <= PAYLOAD_SIZE.
    if (!pb_encode(&stream, datalink_ReliableRecord_fields, &message))
    {
        return false;
    }
    return m_port.sendFromService(Destination::ToNode(target),
                                  RELIABLE_RECORD_ID,
                                  Delivery::ACKED,
                                  std::span(bytes).first(stream.bytes_written),
                                  now) == NodeLayer::SendResult::OK;
}

} // namespace quadrille::datalink
