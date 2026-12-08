#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/reliable_record_slot.hpp"
#include "datalink/services/ground_sender_base.hpp"

#include <pb.h>
#include <pb_encode.h>

#include <array>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class DatalinkManager;

/**
 * @brief The sender of a message type through the reliable delivery: each message is kept until the
 *        backend acknowledges it, and sent again while it does not
 *
 * The records are sent by the thread of datalink while a backend is heard, into the room of the
 * window of the first hop towards it; held while it is not, and every record held is sent again
 * when a backend appears (docs/architecture/components/datalink.md).
 * @note A member of its owner, made at start-up once the manager is started; see
 *       GroundSenderBase.
 * @tparam TMessage The structure nanopb makes of the message, with a msgid of a component
 */
template <class TMessage>
class GroundSender : public GroundSenderBase
{
    using Descriptor = nanopb::MessageDescriptor<TMessage>;
    static_assert(Descriptor::has_msgid(), "the message has no msgid option");
    static_assert(Descriptor::msgid() >= FIRST_COMPONENT_MESSAGE_ID,
                  "the ids below FIRST_COMPONENT_MESSAGE_ID belong to datalink");

  public:
    /**
     * @brief Constructor: links the sender in its manager
     * @param manager The manager; must outlive the sender
     * @param slots The places of the records held, emptied here; their number bounds the records
     *              held, and must outlive the sender
     */
    GroundSender(DatalinkManager &manager, std::span<ReliableRecordSlot> slots)
        : GroundSenderBase(manager, Descriptor::msgid(), slots)
    {
    }

    /** @brief Nothing special: the base unlinks it */
    ~GroundSender() = default;

    GroundSender(const GroundSender &) = delete;
    GroundSender(GroundSender &&) = delete;
    GroundSender &operator=(const GroundSender &) = delete;
    GroundSender &operator=(GroundSender &&) = delete;

    /**
     * @brief Keep a message until the backend acknowledges it
     * @note Encodes on the stack of the caller, then copies under the lock and returns at once:
     *       from any thread, never from an interrupt. Logs nothing, the failure being returned.
     * @param message The message
     * @return OK when kept, else why it is dropped
     */
    [[nodiscard]] GroundSendResult send(const TMessage &message)
    {
        std::array<std::uint8_t, RELIABLE_PAYLOAD_SIZE> payload{};
        pb_ostream_t stream = pb_ostream_from_buffer(payload.data(), payload.size());
        if (!pb_encode(&stream, Descriptor::fields(), &message))
        {
            return GroundSendResult::TOO_LARGE;
        }
        return push(std::span<const std::uint8_t>(payload).first(stream.bytes_written));
    }
};

} // namespace quadrille::datalink
