#pragma once

#include "datalink/models/link_timing.hpp"

#include <chrono>

namespace quadrille::datalink
{

/**
 * @brief The times of a link layer over a UART, where to start from
 *
 * `ackTimeout` covers a round trip with a full window queued on each way even at
 * 921600 baud; `neighbourLostAfter` stays longer than the life of a frame,
 * `ackTimeout` x (`retries` + 1).
 */
constexpr LinkTiming UART_TIMING{
    .ackTimeout = std::chrono::milliseconds(150),
    .retries = 3,
    .keepaliveAfter = std::chrono::milliseconds(100),
    .neighbourLostAfter = std::chrono::milliseconds(800),
    .beaconPeriod = std::chrono::milliseconds(50),
};

/** @brief The times of a link layer over UDP, where to start from */
constexpr LinkTiming UDP_TIMING{
    .ackTimeout = std::chrono::milliseconds(100),
    .retries = 3,
    .keepaliveAfter = std::chrono::milliseconds(500),
    .neighbourLostAfter = std::chrono::milliseconds(1500),
    .beaconPeriod = std::chrono::milliseconds(250),
};

static_assert(UART_TIMING.isConsistent(), "UART_TIMING: a frame must die before it is forgotten");
static_assert(UDP_TIMING.isConsistent(), "UDP_TIMING: a frame must die before it is forgotten");

} // namespace quadrille::datalink
