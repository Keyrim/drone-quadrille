#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/abs_datalink_service_port.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/services/reliable_stream.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "datalink/utilities/reliable_encoding.hpp"

#include <pb.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink
{

class DatalinkManager;

/**
 * @brief The sender of a message type through the reliable delivery to one node of a type, the
 *        first heard: each message is kept until a node of the type acknowledges it, and given to
 *        it once
 *
 * One stream, opened at construction with no target. Its target is the first node of the type
 * heard: found in the table once the sender is linked, or the first that appears while the stream
 * has none. It stays while it is heard. When it is lost, the stream is re-targeted to another node
 * of the type heard, if any, else keeps it; a node of the type that appears while the target is
 * lost becomes the target. A re-target makes every record held due at once to the new target.
 * With no node of the type heard, the records are kept, up to the places of the stream, and go
 * when one is. The target forgotten from the table drops nothing, unlike ReliableSenderBase: the
 * stream loses its target, and keeps every record for the next node of the type.
 *
 * @note A member of its owner, made at start-up once the manager is started; see
 *       ReliableSenderBase. Its storage needs one stream; the others stay closed.
 * @tparam TMessage The structure nanopb makes of the message, with a msgid of a component
 */
template <class TMessage>
class OneOfTypeSender final : public ReliableSenderBase
{
    using Descriptor = nanopb::MessageDescriptor<TMessage>;
    static_assert(Descriptor::has_msgid(), "the message has no msgid option");
    static_assert(Descriptor::msgid() >= FIRST_COMPONENT_MESSAGE_ID,
                  "the ids below FIRST_COMPONENT_MESSAGE_ID belong to datalink");

  public:
    /**
     * @brief Constructor: opens the stream, links the sender in its manager once whole, unless its
     *        type is sent already, then targets the first node of the type heard, if any
     * @param manager The manager; must outlive the sender
     * @param type The type of the nodes sent to
     * @param storage One stream and its places (ReliableSenderBuffers<1, SLOTS>), emptied here;
     *                must outlive the sender
     */
    OneOfTypeSender(DatalinkManager &manager, NodeType type, ReliableSenderStorage storage)
        : ReliableSenderBase(manager, Descriptor::msgid(), storage),
          m_type(type),
          // Before link(): the sender is not known to the thread of datalink yet.
          m_stream(openStream(std::nullopt))
    {
        link(); // the thread of datalink calls the sender from here on
        if (!isLinked())
        {
            return;
        }
        port().runLocked(this, [](void *context) {
            static_cast<OneOfTypeSender *>(context)->targetIfNone();
        });
    }

    /** @brief Unlinks the sender first: the thread of datalink calls it no more */
    ~OneOfTypeSender()
    {
        unlink();
    }

    OneOfTypeSender(const OneOfTypeSender &) = delete;
    OneOfTypeSender(OneOfTypeSender &&) = delete;
    OneOfTypeSender &operator=(const OneOfTypeSender &) = delete;
    OneOfTypeSender &operator=(OneOfTypeSender &&) = delete;

    /**
     * @brief Keep a message until a node of the type acknowledges it
     * @note Encodes on the stack of the caller, then copies under the lock and returns at once:
     *       from any thread but an interrupt, never from a method of a service of the manager.
     *       Logs nothing, the failure being returned: a sink of the logs may call it, the thread of
     *       datalink releasing its lock around its own logs.
     * @param message The message
     * @return OK when kept, also with no node of the type heard; else why it is dropped:
     *         TOO_LARGE, FULL (no place left, or no stream in the storage) or NOT_LINKED
     */
    [[nodiscard]] ReliableSendResult send(const TMessage &message)
    {
        if (!isLinked())
        {
            return ReliableSendResult::NOT_LINKED;
        }
        std::array<std::uint8_t, RELIABLE_PAYLOAD_SIZE> payload{};
        const std::optional<std::size_t> size = codec::encodeReliable(message, std::span(payload));
        if (!size.has_value())
        {
            return ReliableSendResult::TOO_LARGE;
        }
        struct Push
        {
            OneOfTypeSender *sender{};
            std::span<const std::uint8_t> payload;
            ReliableSendResult result{};
        } push{.sender = this,
               .payload = std::span<const std::uint8_t>(payload).first(*size),
               .result = ReliableSendResult::FULL};
        port().runLocked(&push, [](void *context) {
            Push &each = *static_cast<Push *>(context);
            if (each.sender->m_stream != nullptr)
            {
                each.result = each.sender->pushInto(*each.sender->m_stream, each.payload);
            }
        });
        return push.result;
    }

  private:
    /** @brief Keeps every record, and targets another node of the type heard, if any */
    void onTargetForgotten(ReliableStream &stream) override
    {
        stream.retarget(firstHeard(stream.target()));
    }

    /** @brief Makes the records held due to the node if it is the target; targets the node if it
     *         is of the type and the stream has no target, or a target lost */
    void onNodeAppeared(NodeId node, NodeType type) override
    {
        ReliableSenderBase::onNodeAppeared(node, type);
        if (type != m_type || m_stream == nullptr)
        {
            return;
        }
        const std::optional<NodeId> target = m_stream->target();
        if (!target.has_value() || (*target != node && !port().isHeard(*target)))
        {
            m_stream->retarget(node);
        }
    }

    /** @brief Re-targets the stream to another node of the type heard, if the node lost is its
     *         target and one is; else the stream keeps its target and its records */
    void onNodeLost(NodeId node, NodeType type) override
    {
        ReliableSenderBase::onNodeLost(node, type);
        if (m_stream == nullptr || m_stream->target() != node)
        {
            return;
        }
        const std::optional<NodeId> other = firstHeard(node);
        if (other.has_value())
        {
            m_stream->retarget(other);
        }
    }

    /**
     * @brief Targets the first node of the type heard, if the stream has no target; the lock held
     * @note Called by the constructor, out of the thread of datalink: process() of the base skips
     *       a stream with no target, so it is never in the middle of this stream when this changes
     *       its target.
     */
    void targetIfNone()
    {
        if (m_stream == nullptr || m_stream->target().has_value())
        {
            return; // a node that appeared since link() is the target already
        }
        const std::optional<NodeId> heard = firstHeard(std::nullopt);
        if (heard.has_value())
        {
            m_stream->retarget(heard);
        }
    }

    /**
     * @brief Find the first node of the type heard in the table, the lock held
     * @param except A node left out, if any
     * @return The node, or nothing when none is heard
     */
    [[nodiscard]] std::optional<NodeId> firstHeard(std::optional<NodeId> except)
    {
        struct Find
        {
            std::optional<NodeId> except;
            std::optional<NodeId> found;
        } find{.except = except, .found = std::nullopt};
        port().forEachNodeOfLockHeld(m_type, &find, [](void *context, NodeId node, bool lost) {
            Find &each = *static_cast<Find *>(context);
            if (!lost && !each.found.has_value() && each.except != node)
            {
                each.found = node;
            }
        });
        return find.found;
    }

    NodeType m_type;
    /** @brief The one stream, open from the constructor on; nullptr when the storage has none */
    ReliableStream *m_stream;
};

} // namespace quadrille::datalink
