#pragma once

#include "datalink/types/node_id.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <optional>

namespace quadrille::datalink
{

/**
 * @brief What the receiver of the reliable delivery knows of the stream of one start of a sender
 *        and one message type, in a place given by the program
 */
struct ReliableReceiveState
{
    bool used{false};            ///< The place holds a stream
    NodeId source{};             ///< The node that sends it
    std::uint32_t senderStart{}; ///< The start number of that node
    std::uint32_t messageId{};   ///< The id of the message of the stream
    std::uint32_t upTo{};        ///< Every record up to this number is taken
    std::uint64_t above{};       ///< Bit i set: the record upTo + 1 + i is taken
    bool ackDue{false};          ///< A record was taken, or came again, since the last ack
    std::optional<time::TimePoint<time::SystemClock>> lastAck; ///< When the last ack was sent
};

} // namespace quadrille::datalink
