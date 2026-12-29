#pragma once

#include "datalink/models/link_timing.hpp"

#include <chrono>

namespace quadrille::datalink
{

/**
 * @brief The times of a link over a UART, where to start from
 *
 * `ackTimeout` covers a round trip with a full window queued on each way, at the baud rate of the
 * configuration; `neighbourLostAfter` stays longer than the life of a frame,
 * `ackTimeout` x (`retries` + 1); `bulkRetry` is above the time that the full lane of the board
 * takes on the line: a lane of many more blocks needs a longer one.
 */
constexpr LinkTiming UART_TIMING{
    .ackTimeout = std::chrono::milliseconds(150),
    .retries = 3,
    .keepaliveAfter = std::chrono::milliseconds(100),
    .neighbourLostAfter = std::chrono::milliseconds(800),
    .beaconPeriod = std::chrono::milliseconds(50),
    .bulkRetry = std::chrono::milliseconds(30),
};

/**
 * @brief The times of a link over UDP, where to start from
 *
 * `bulkRetry` is above the round trips a busy Wi-Fi network gives.
 */
constexpr LinkTiming UDP_TIMING{
    .ackTimeout = std::chrono::milliseconds(100),
    .retries = 3,
    .keepaliveAfter = std::chrono::milliseconds(500),
    .neighbourLostAfter = std::chrono::milliseconds(1500),
    .beaconPeriod = std::chrono::milliseconds(250),
    .bulkRetry = std::chrono::milliseconds(100),
};

static_assert(UART_TIMING.isConsistent(), "UART_TIMING: a frame must die before it is forgotten");
static_assert(UDP_TIMING.isConsistent(), "UDP_TIMING: a frame must die before it is forgotten");

} // namespace quadrille::datalink
