#pragma once

#include "datalink/services/sequence_window.hpp"
#include "datalink/types/node_id.hpp"

#include <act_os/clock.hpp>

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
    SequenceWindow window{};     ///< The records taken, from upTo + 1 on
    bool ackDue{false};          ///< A record was taken, or came again, since the last ack
    std::optional<act::os::Clock::time_point> lastAck; ///< When the last ack was sent
};

} // namespace quadrille::datalink
