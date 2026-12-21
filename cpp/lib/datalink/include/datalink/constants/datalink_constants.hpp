#pragma once

#include "datalink.pb.h"

#include <act_os/clock.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace quadrille::datalink
{

/** @brief The version of the protocol of the links */
constexpr std::uint8_t PROTOCOL_VERSION = 2;

/** @name The ids of the messages; the ids 4 to 15 are reserved to datalink */
///@{
constexpr std::uint32_t ANNOUNCEMENT_ID = 1;    ///< datalink.Announcement
constexpr std::uint32_t RELIABLE_RECORD_ID = 2; ///< datalink.ReliableRecord
constexpr std::uint32_t RELIABLE_ACK_ID = 3;    ///< datalink.ReliableAck
constexpr std::uint32_t FIRST_COMPONENT_MESSAGE_ID =
    16;                                              ///< diag.LogLine; the first id of a component
constexpr std::uint32_t FIRST_TEST_MESSAGE_ID = 100; ///< The first id of the test messages
///@}

/** @brief The size of a block, in bytes: the kind and the id of the link layer, and the largest
 *         an envelope encodes to */
constexpr std::size_t BLOCK_SIZE = 2 + datalink_Envelope_size;

/** @brief The size of the largest datagram of a UDP link, in bytes: below the 1472 bytes of a UDP
 *         payload in one Wi-Fi frame */
constexpr std::size_t UDP_DATAGRAM_SIZE = 1400;

/** @brief The smallest datagram that holds a block of BLOCK_SIZE: the format byte, the length and
 *         the block. A UDP link of this size sends one block per datagram, whatever its size */
constexpr std::size_t ONE_BLOCK_DATAGRAM_SIZE = BLOCK_SIZE + 2;

// The length of a block in a datagram is one byte.
static_assert(BLOCK_SIZE <= std::numeric_limits<std::uint8_t>::max(),
              "the length of a block in a datagram is one byte");
static_assert(ONE_BLOCK_DATAGRAM_SIZE <= UDP_DATAGRAM_SIZE,
              "a datagram of UDP_DATAGRAM_SIZE must hold one block");

/** @brief The size of the payload of an envelope, in bytes; a larger message is refused */
constexpr std::size_t PAYLOAD_SIZE = 224;

/** @brief The size of a message sent through the reliable delivery, in bytes */
constexpr std::size_t RELIABLE_PAYLOAD_SIZE = 192;

// The sizes above are those of datalink.options, and the ids those of the generated messages.
static_assert(sizeof(datalink_Envelope::payload.bytes) == PAYLOAD_SIZE,
              "datalink.options: Envelope.payload max_size must be PAYLOAD_SIZE");
static_assert(sizeof(datalink_ReliableRecord::payload.bytes) == RELIABLE_PAYLOAD_SIZE,
              "datalink.options: ReliableRecord.payload max_size must be RELIABLE_PAYLOAD_SIZE");
static_assert(datalink_ReliableRecord_size <= PAYLOAD_SIZE,
              "a reliable record must fit the payload of an envelope");
static_assert(nanopb::MessageDescriptor<datalink_Announcement>::msgid() == ANNOUNCEMENT_ID,
              "datalink.options: Announcement msgid must be ANNOUNCEMENT_ID");
static_assert(nanopb::MessageDescriptor<datalink_ReliableRecord>::msgid() == RELIABLE_RECORD_ID,
              "datalink.options: ReliableRecord msgid must be RELIABLE_RECORD_ID");
static_assert(nanopb::MessageDescriptor<datalink_ReliableAck>::msgid() == RELIABLE_ACK_ID,
              "datalink.options: ReliableAck msgid must be RELIABLE_ACK_ID");

/** @brief The most links a node has */
constexpr std::size_t MAX_LINKS = 2;

/** @brief The default window of a link: the most blocks in flight to one neighbour on it */
constexpr std::size_t MAX_IN_FLIGHT_PER_NEIGHBOUR = 16;

/**
 * @brief The largest window of a link: the most DATA in flight to one neighbour it can be given
 * @note Less than the 64 ids the bitmap of a receiver holds below its highest id.
 */
constexpr std::size_t MAX_WINDOW = 63;

/** @brief The period of the announcements of a node, on the system clock */
constexpr act::os::Clock::duration ANNOUNCE_PERIOD = std::chrono::milliseconds(250);

/** @brief The silence after which a node is lost, on the system clock */
constexpr act::os::Clock::duration LOST_AFTER = std::chrono::seconds(1);

/** @brief The wait before the reliable delivery sends a record again, on the system clock */
constexpr act::os::Clock::duration RELIABLE_RETRY = std::chrono::seconds(1);

/** @brief The period of the acknowledgements of the reliable delivery, on the system clock */
constexpr act::os::Clock::duration RELIABLE_ACK_PERIOD = std::chrono::milliseconds(50);

/** @brief The records of the reliable delivery in flight at once */
constexpr std::size_t RELIABLE_WINDOW = 64;

/** @brief The period of the work of the thread of datalink, on the system clock */
constexpr act::os::Clock::duration TICK_PERIOD = std::chrono::milliseconds(10);

/** @brief The blocks received that wait for the thread of datalink by default, and the most
 *         taken in one turn; one more is dropped */
constexpr std::size_t RECEIVED_FRAMES = 16;

/** @brief The messages sent that wait for the thread of datalink; one more is refused */
constexpr std::size_t OUTGOING_FRAMES = 16;

} // namespace quadrille::datalink
