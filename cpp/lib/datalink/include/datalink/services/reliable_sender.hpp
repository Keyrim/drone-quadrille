#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/reliable_sender_base.hpp"
#include "datalink/types/node_id.hpp"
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
 * @brief The sender of a message type through the reliable delivery, to a node chosen at each
 *        send: each message is kept until that node acknowledges it, and given to it once
 *
 * A stream per destination at once, opened at the first send to it, freed when the destination is
 * forgotten from the table of the nodes; see ReliableSenderBase.
 * @note A member of its owner, made at start-up once the manager is started; see
 *       ReliableSenderBase.
 * @tparam TMessage The structure nanopb makes of the message, with a msgid of a component
 */
template <class TMessage>
class ReliableSender final : public ReliableSenderBase
{
    using Descriptor = nanopb::MessageDescriptor<TMessage>;
    static_assert(Descriptor::has_msgid(), "the message has no msgid option");
    static_assert(Descriptor::msgid() >= FIRST_COMPONENT_MESSAGE_ID,
                  "the ids below FIRST_COMPONENT_MESSAGE_ID belong to datalink");

  public:
    /**
     * @brief Constructor: links the sender in its manager once whole, unless its type is sent
     *        already
     * @param manager The manager; must outlive the sender
     * @param storage The streams, one per destination at once, and their places
     *                (ReliableSenderBuffers), emptied here; must outlive the sender
     */
    ReliableSender(DatalinkManager &manager, ReliableSenderStorage storage)
        : ReliableSenderBase(manager, Descriptor::msgid(), storage)
    {
        link(); // last: the thread of datalink calls the sender from here on
    }

    /** @brief Unlinks the sender first: the thread of datalink calls it no more */
    ~ReliableSender()
    {
        unlink();
    }

    ReliableSender(const ReliableSender &) = delete;
    ReliableSender(ReliableSender &&) = delete;
    ReliableSender &operator=(const ReliableSender &) = delete;
    ReliableSender &operator=(ReliableSender &&) = delete;

    /**
     * @brief Keep a message until a node acknowledges it
     * @note Encodes on the stack of the caller, then copies under the lock and returns at once:
     *       from any thread but an interrupt, never from a method of a service of the manager.
     *       Logs nothing, the failure being returned.
     * @param destination The node, in the table of the nodes; lost, the message waits until it is
     *                    heard again
     * @param message The message
     * @return OK when kept, else why it is dropped
     */
    [[nodiscard]] ReliableSendResult send(NodeId destination, const TMessage &message)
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
        return pushTo(destination, std::span<const std::uint8_t>(payload).first(*size));
    }
};

} // namespace quadrille::datalink
