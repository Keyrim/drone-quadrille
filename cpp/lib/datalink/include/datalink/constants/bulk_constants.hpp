#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>

#include "act_os/clock.hpp"

namespace quadrille::datalink
{

/** @brief The size of the header of a bulk block, in bytes (codec::encodeBulkHeader()) */
constexpr std::size_t BULK_HEADER_SIZE = 24;
/** @brief The size of the largest bulk block, header included, in bytes: the UDP payload of one
 *         Wi-Fi frame, 1500 bytes less the headers of IPv4 and UDP */
constexpr std::size_t BULK_BLOCK_SIZE = 1472;
/** @brief The most bytes a bulk block carries */
constexpr std::size_t BULK_PAYLOAD_SIZE = BULK_BLOCK_SIZE - BULK_HEADER_SIZE;
/** @brief The size of the acknowledgement of bulk blocks, in bytes (codec::encodeBulkAck()) */
constexpr std::size_t BULK_ACK_SIZE = 26;

/** @brief The bits of the number of a bulk block: the numbers go round at 2^24 */
constexpr unsigned BULK_SEQUENCE_BITS = 24;
/** @brief The most blocks a lane holds: as many as an acknowledgement tells apart, from its first
 *         missing one on */
constexpr std::size_t MAX_BULK_SLOTS = 64;
/** @brief The window of a sender: a block goes only when fewer than this many numbers separate it
 *         from the oldest block of its start that may still come. Its receiver, which tells as many
 *         apart from the first it misses on, would refuse one past them. */
constexpr std::uint32_t BULK_WINDOW = 64;

/** @brief A block sent is taken for lost once one sent this many blocks later is acknowledged: UDP
 *         may swap two datagrams */
constexpr std::uint32_t BULK_REORDER = 3;
/** @brief The longest a block received waits for its acknowledgement when its sender does not ask
 *         for one, on the system clock */
constexpr act::os::Clock::duration BULK_ACK_DELAY = std::chrono::milliseconds(15);
/** @brief The wait before a block with no acknowledgement goes again over the UART, on the system
 *         clock: above the time a full lane of the board takes on the line, 12 ms at 10.5 Mbaud */
constexpr act::os::Clock::duration BULK_UART_RETRY = std::chrono::milliseconds(30);
/** @brief The same over UDP: above the round trips a busy Wi-Fi network gives */
constexpr act::os::Clock::duration BULK_UDP_RETRY = std::chrono::milliseconds(100);
/** @brief The longest the next hop goes without an acknowledgement before a relay takes its link
 * for cut, on the system clock: above the pauses of a busy Wi-Fi network, and below the time a
 *         light load takes to fill the relay */
constexpr act::os::Clock::duration BULK_LATE_ACK = std::chrono::milliseconds(100);

} // namespace quadrille::datalink
