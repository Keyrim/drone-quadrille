#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/destination.hpp"
#include "datalink/types/node_id.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

/** @brief What goes through the links: who sends a message, where it goes, and the message */
struct Envelope
{
    NodeId source{};                                  ///< The node that sends the message
    Destination destination{Destination::ToNode(0)};  ///< Where the message goes
    std::uint32_t messageId{};                        ///< The id of the message
    std::array<std::uint8_t, PAYLOAD_SIZE> payload{}; ///< The encoded message
    std::size_t payloadSize{};                        ///< The bytes of payload in use
};

} // namespace quadrille::datalink
