#pragma once

#include "datalink.pb.h"
#include "time/types/clocks.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

/** @brief The version of the protocol of the links */
constexpr std::uint8_t PROTOCOL_VERSION = 1;

/** @name The kinds of a link block */
///@{
constexpr std::uint8_t LINK_KIND_DATA = 1;        ///< A block of data, acknowledged
constexpr std::uint8_t LINK_KIND_ACK = 2;         ///< The acknowledgement of a data block
constexpr std::uint8_t LINK_KIND_HELLO = 3;       ///< The greeting of a neighbour
constexpr std::uint8_t LINK_KIND_HELLO_ACK = 4;   ///< The answer to a greeting
constexpr std::uint8_t LINK_KIND_NACK = 5;        ///< The refusal of a data block
constexpr std::uint8_t LINK_KIND_KEEPALIVE = 6;   ///< Sent to a quiet neighbour to keep it
constexpr std::uint8_t LINK_KIND_DATA_NO_ACK = 7; ///< A block of data that is not acknowledged
///@}

/** @name The ids of the messages; the ids 4 to 15 are reserved to datalink */
///@{
constexpr std::uint32_t ANNOUNCEMENT_ID = 1;  ///< datalink.Announcement
constexpr std::uint32_t GROUND_RECORD_ID = 2; ///< datalink.GroundRecord
constexpr std::uint32_t GROUND_ACK_ID = 3;    ///< datalink.GroundAck
constexpr std::uint32_t FIRST_COMPONENT_MESSAGE_ID =
    16;                                              ///< diag.LogLine; the first id of a component
constexpr std::uint32_t FIRST_TEST_MESSAGE_ID = 100; ///< The first id of the test messages
///@}

/** @brief The size of a block, in bytes: the kind and the version of the link, and the largest an
 *         envelope encodes to */
constexpr std::size_t BLOCK_SIZE = 2 + datalink_Envelope_size;

/** @brief The size of the payload of an envelope, in bytes; a larger message is refused */
constexpr std::size_t PAYLOAD_SIZE = 224;

/** @brief The size of a message sent through the ground delivery, in bytes */
constexpr std::size_t GROUND_PAYLOAD_SIZE = 192;

// The sizes above are those of datalink.options, and the ids those of the generated messages.
static_assert(sizeof(datalink_Envelope::payload.bytes) == PAYLOAD_SIZE,
              "datalink.options: Envelope.payload max_size must be PAYLOAD_SIZE");
static_assert(sizeof(datalink_GroundRecord::payload.bytes) == GROUND_PAYLOAD_SIZE,
              "datalink.options: GroundRecord.payload max_size must be GROUND_PAYLOAD_SIZE");
static_assert(datalink_GroundRecord_size <= PAYLOAD_SIZE,
              "a ground record must fit the payload of an envelope");
static_assert(nanopb::MessageDescriptor<datalink_Announcement>::msgid() == ANNOUNCEMENT_ID,
              "datalink.options: Announcement msgid must be ANNOUNCEMENT_ID");
static_assert(nanopb::MessageDescriptor<datalink_GroundRecord>::msgid() == GROUND_RECORD_ID,
              "datalink.options: GroundRecord msgid must be GROUND_RECORD_ID");
static_assert(nanopb::MessageDescriptor<datalink_GroundAck>::msgid() == GROUND_ACK_ID,
              "datalink.options: GroundAck msgid must be GROUND_ACK_ID");

/** @brief The most links a node has */
constexpr std::size_t MAX_LINKS = 2;

/** @brief The most blocks in flight to one neighbour on a link */
constexpr std::size_t MAX_IN_FLIGHT_PER_NEIGHBOUR = 16;

/** @brief The period of the announcements of a node, on the system clock */
constexpr time::Duration ANNOUNCE_PERIOD = std::chrono::milliseconds(250);

/** @brief The silence after which a node is lost, on the system clock */
constexpr time::Duration LOST_AFTER = std::chrono::seconds(1);

/** @brief The wait before the ground delivery sends a record again, on the system clock */
constexpr time::Duration GROUND_RETRY = std::chrono::seconds(1);

/** @brief The period of the acknowledgements of the ground delivery, on the system clock */
constexpr time::Duration GROUND_ACK_PERIOD = std::chrono::milliseconds(50);

/** @brief The records of the ground delivery in flight at once */
constexpr std::size_t GROUND_WINDOW = 64;

/** @brief The period of the work of the thread of datalink, on the system clock */
constexpr time::Duration TICK_PERIOD = std::chrono::milliseconds(10);

} // namespace quadrille::datalink
