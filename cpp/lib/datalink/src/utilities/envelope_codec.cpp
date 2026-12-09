#include "datalink/utilities/envelope_codec.hpp"

#include "datalink.pb.h"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/models/envelope.hpp"
#include "datalink/types/node_type.hpp"

#include <pb.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::datalink::codec
{

// NOLINTBEGIN(cppcoreguidelines-pro-type-union-access): the destination of the envelope is a
// oneof, which nanopb makes a union tagged by which_destination.

std::size_t encodeEnvelope(const Envelope &envelope, std::span<std::uint8_t> out)
{
    if (envelope.payloadSize > PAYLOAD_SIZE)
    {
        return 0;
    }

    datalink_Envelope message = datalink_Envelope_init_zero;
    message.source = envelope.source;
    if (envelope.destination.isNode())
    {
        message.which_destination = datalink_Envelope_to_node_tag;
        message.destination.to_node = envelope.destination.node();
    }
    else
    {
        message.which_destination = datalink_Envelope_to_type_tag;
        message.destination.to_type = static_cast<datalink_NodeType>(envelope.destination.type());
    }
    message.message_id = envelope.messageId;
    message.payload.size = static_cast<pb_size_t>(envelope.payloadSize);
    std::copy_n(envelope.payload.begin(), envelope.payloadSize, message.payload.bytes);

    pb_ostream_t stream = pb_ostream_from_buffer(out.data(), out.size());
    if (!pb_encode(&stream, datalink_Envelope_fields, &message))
    {
        return 0;
    }
    return stream.bytes_written;
}

std::optional<Envelope> decodeEnvelope(std::span<const std::uint8_t> bytes)
{
    datalink_Envelope message = datalink_Envelope_init_zero;
    pb_istream_t stream = pb_istream_from_buffer(bytes.data(), bytes.size());
    if (!pb_decode(&stream, datalink_Envelope_fields, &message))
    {
        return std::nullopt;
    }

    Envelope envelope;
    if (message.which_destination == datalink_Envelope_to_node_tag)
    {
        envelope.destination = Destination::ToNode(message.destination.to_node);
    }
    else if (message.which_destination == datalink_Envelope_to_type_tag &&
             message.destination.to_type >= datalink_NodeType_FLIGHT_CONTROLLER &&
             message.destination.to_type <= datalink_NodeType_BACKEND)
    {
        envelope.destination =
            Destination::EveryNodeOf(static_cast<NodeType>(message.destination.to_type));
    }
    else
    {
        return std::nullopt;
    }
    if (message.payload.size > PAYLOAD_SIZE)
    {
        return std::nullopt;
    }

    envelope.source = message.source;
    envelope.messageId = message.message_id;
    envelope.payloadSize = message.payload.size;
    std::copy_n(message.payload.bytes, message.payload.size, envelope.payload.begin());
    return envelope;
}

// NOLINTEND(cppcoreguidelines-pro-type-union-access)

} // namespace quadrille::datalink::codec
