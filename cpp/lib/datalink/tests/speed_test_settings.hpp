#pragma once

#include "datalink/types/node_type.hpp"

#include <cstdint>

// The options of a run of LinkSpeedTest, read by the programs of both boards so that the two ends
// never differ. To run it another way, or at another baud rate, change them here and flash both
// boards again.

namespace quadrille::datalink
{

/** @brief The baud rate of the link between the boards: each program gives it to its link */
constexpr std::uint32_t SPEED_TEST_BAUD = 921'600;

/** @brief The flight controller board sends its records */
constexpr bool FLIGHT_CONTROLLER_SENDS = true;

/** @brief The Wi-Fi module sends its records */
constexpr bool GATEWAY_SENDS = true;

static_assert(
    FLIGHT_CONTROLLER_SENDS || GATEWAY_SENDS,
    "no board sends: the test would take nothing to count and report PASSED having tested "
    "nothing");

/**
 * @brief Tell whether a node sends its records in the speed test
 * @param type The type of the node
 * @return FLIGHT_CONTROLLER_SENDS for a flight controller, GATEWAY_SENDS for a gateway, false for
 *         any other type
 */
[[nodiscard]] constexpr bool speedTestSends(NodeType type)
{
    switch (type)
    {
        case NodeType::FLIGHT_CONTROLLER:
            return FLIGHT_CONTROLLER_SENDS;
        case NodeType::GATEWAY:
            return GATEWAY_SENDS;
        case NodeType::BACKEND:
            break;
    }
    return false;
}

} // namespace quadrille::datalink
