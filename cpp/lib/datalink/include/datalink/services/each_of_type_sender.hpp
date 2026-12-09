#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/each_send_outcome.hpp"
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
 * @brief The sender of a message type through the reliable delivery to each node of a type: each
 *        node gets its own copy of each message, kept until it acknowledges it, and given to it
 *        once
 *
 * A stream per node of the type, opened for each node of the type in the table once the sender is
 * linked, lost or not, and for each that appears after; freed when the node is forgotten from the
 * table, its records dropped and counted (ReliableSenderBase). A node of the type that finds no
 * stream free is counted in refusedNoStream, each time it appears, and gets nothing until it
 * appears again with a stream free.
 *
 * A send keeps the message in the stream of each node of the type in the table at the time of the
 * send, lost ones included, each copy with its own number: a node lost gets it when it is heard
 * again, and a node that does not acknowledge fills its own stream only. A node that appears later
 * does not get the messages sent before.
 *
 * @note A member of its owner, made at start-up once the manager is started; see
 *       ReliableSenderBase.
 * @tparam TMessage The structure nanopb makes of the message, with a msgid of a component
 */
template <class TMessage>
class EachOfTypeSender final : public ReliableSenderBase
{
    using Descriptor = nanopb::MessageDescriptor<TMessage>;
    static_assert(Descriptor::has_msgid(), "the message has no msgid option");
    static_assert(Descriptor::msgid() >= FIRST_COMPONENT_MESSAGE_ID,
                  "the ids below FIRST_COMPONENT_MESSAGE_ID belong to datalink");

  public:
    /**
     * @brief Constructor: links the sender in its manager once whole, unless its type is sent
     *        already, then opens a stream for each node of the type in the table
     * @param manager The manager; must outlive the sender
     * @param type The type of the nodes sent to
     * @param storage The streams, one per node of the type at once, and their places
     *                (ReliableSenderBuffers), emptied here; must outlive the sender
     */
    EachOfTypeSender(DatalinkManager &manager, NodeType type, ReliableSenderStorage storage)
        : ReliableSenderBase(manager, Descriptor::msgid(), storage),
          m_type(type)
    {
        link(); // the thread of datalink calls the sender from here on
        if (!isLinked())
        {
            return;
        }
        port().runLocked(this, [](void *context) {
            auto &sender = *static_cast<EachOfTypeSender *>(context);
            sender.port().forEachNodeOfLockHeld(
                sender.m_type,
                &sender,
                [](void *visited, NodeId node, bool /*lost*/) {
                    static_cast<EachOfTypeSender *>(visited)->openFor(node);
                });
        });
    }

    /** @brief Unlinks the sender first: the thread of datalink calls it no more */
    ~EachOfTypeSender()
    {
        unlink();
    }

    EachOfTypeSender(const EachOfTypeSender &) = delete;
    EachOfTypeSender(EachOfTypeSender &&) = delete;
    EachOfTypeSender &operator=(const EachOfTypeSender &) = delete;
    EachOfTypeSender &operator=(EachOfTypeSender &&) = delete;

    /**
     * @brief Keep a message for each node of the type, until each acknowledges it
     * @note Encodes once on the stack of the caller, then copies into each stream under the lock
     *       and returns at once: from any thread but an interrupt, never from a method of a
     *       service of the manager. Logs nothing, the failure being returned.
     * @param message The message
     * @return OK once encoded, with how many streams took it and how many refused it, full; else
     *         TOO_LARGE or NOT_LINKED, and no stream took it
     */
    [[nodiscard]] EachSendOutcome send(const TMessage &message)
    {
        if (!isLinked())
        {
            return EachSendOutcome{.result = ReliableSendResult::NOT_LINKED};
        }
        std::array<std::uint8_t, RELIABLE_PAYLOAD_SIZE> payload{};
        const std::optional<std::size_t> size = codec::encodeReliable(message, std::span(payload));
        if (!size.has_value())
        {
            return EachSendOutcome{.result = ReliableSendResult::TOO_LARGE};
        }
        struct Push
        {
            EachOfTypeSender *sender{};
            std::span<const std::uint8_t> payload;
            EachSendOutcome outcome;
        } push{.sender = this,
               .payload = std::span<const std::uint8_t>(payload).first(*size),
               .outcome = {}};
        port().runLocked(&push, [](void *context) {
            Push &each = *static_cast<Push *>(context);
            // Each node of the type in the table has its stream, unless none was free for it.
            each.sender->port().forEachNodeOfLockHeld(
                each.sender->m_type,
                &each,
                [](void *visited, NodeId node, bool /*lost*/) {
                    Push &walk = *static_cast<Push *>(visited);
                    ReliableStream *stream = walk.sender->streamOf(node);
                    if (stream == nullptr)
                    {
                        return;
                    }
                    if (walk.sender->pushInto(*stream, walk.payload) == ReliableSendResult::OK)
                    {
                        ++walk.outcome.taken;
                    }
                    else
                    {
                        ++walk.outcome.refused;
                    }
                });
        });
        return push.outcome;
    }

  private:
    /** @brief Makes the records held due to the node if it has a stream; opens one for it if it
     *         is of the type and has none */
    void onNodeAppeared(NodeId node, NodeType type) override
    {
        ReliableSenderBase::onNodeAppeared(node, type);
        if (type == m_type)
        {
            openFor(node);
        }
    }

    /** @brief Opens a stream for a node if it has none; counts it in refusedNoStream when none is
     *         free; the lock held */
    void openFor(NodeId node)
    {
        if (streamOf(node) != nullptr)
        {
            return;
        }
        if (openStream(node) == nullptr)
        {
            countNoStream();
        }
    }

    NodeType m_type;
};

} // namespace quadrille::datalink
