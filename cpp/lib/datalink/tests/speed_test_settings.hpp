#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/types/node_type.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

// The options of a run of LinkSpeedTest, read by the programs of the boards and of the ground so
// that the ends never differ. To run it on another path, another way, or at another baud rate,
// change them here, then build and flash every program of the path again.
//
// The window and the datagram size below are those of the UDP links of the speed test. The UART
// links keep MAX_IN_FLIGHT_PER_NEIGHBOUR. The relay of the Wi-Fi module keeps that window on both
// its links, whatever SPEED_TEST_UDP_WINDOW, for the RAM of the module; its UDP link takes
// SPEED_TEST_DATAGRAM_SIZE.

namespace quadrille::datalink
{

/** @brief The path a run of the speed test measures, from one end to the other */
enum class SpeedTestPath : std::uint8_t
{
    UART,  ///< The flight controller board and the Wi-Fi module, over the UART
    WIFI,  ///< The Wi-Fi module and the ground, over UDP on the Wi-Fi
    CHAIN, ///< The flight controller board and the ground, the Wi-Fi module relaying
};

/** @brief The path of a run */
constexpr SpeedTestPath SPEED_TEST_PATH = SpeedTestPath::UART;

/** @brief The most DATA in flight to the other end on a UDP link of the speed test, 1 to
 *         MAX_WINDOW: both ends of the WIFI path take the same. CHAIN keeps
 *         MAX_IN_FLIGHT_PER_NEIGHBOUR on both its hops */
constexpr std::size_t SPEED_TEST_UDP_WINDOW = MAX_IN_FLIGHT_PER_NEIGHBOUR;

static_assert(SPEED_TEST_UDP_WINDOW >= 1 && SPEED_TEST_UDP_WINDOW <= MAX_WINDOW,
              "the window of a link is 1 to MAX_WINDOW");

/** @brief The most bytes of a datagram of a UDP link of the speed test: ONE_FRAME_DATAGRAM_SIZE
 *         sends one frame per datagram, UDP_DATAGRAM_SIZE packs several */
constexpr std::size_t SPEED_TEST_DATAGRAM_SIZE = UDP_DATAGRAM_SIZE;

static_assert(SPEED_TEST_DATAGRAM_SIZE >= ONE_FRAME_DATAGRAM_SIZE &&
                  SPEED_TEST_DATAGRAM_SIZE <= UDP_DATAGRAM_SIZE,
              "a datagram holds one frame at least, and no more than UDP_DATAGRAM_SIZE");

/** @brief The baud rate of the UART between the boards, on the paths UART and CHAIN: each
 *         program gives it to its link */
constexpr std::uint32_t SPEED_TEST_BAUD = 10'500'000;

/** @brief The flight controller board sends its records, when an end of the path */
constexpr bool FLIGHT_CONTROLLER_SENDS = true;

/** @brief The Wi-Fi module sends its records, when an end of the path */
constexpr bool GATEWAY_SENDS = true;

/** @brief The ground sends its records, when an end of the path */
constexpr bool GROUND_SENDS = true;

/**
 * @brief Tell whether a node sends its records in the speed test
 * @param type The type of the node
 * @return FLIGHT_CONTROLLER_SENDS for a flight controller, GATEWAY_SENDS for a gateway,
 *         GROUND_SENDS for a backend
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
    return GROUND_SENDS;
}

/**
 * @brief Get the other end of a path, for a node
 * @param self The type of the node
 * @param path The path of the run
 * @return The type of the node at the other end of the path; none when the node is not an end of
 *         the path, as the gateway on CHAIN, which relays
 */
[[nodiscard]] constexpr std::optional<NodeType> speedTestPeer(NodeType self, SpeedTestPath path)
{
    // The two ends of the path.
    NodeType first = NodeType::FLIGHT_CONTROLLER;
    NodeType second = NodeType::GATEWAY;
    switch (path)
    {
        case SpeedTestPath::UART:
            first = NodeType::FLIGHT_CONTROLLER;
            second = NodeType::GATEWAY;
            break;
        case SpeedTestPath::WIFI:
            first = NodeType::GATEWAY;
            second = NodeType::BACKEND;
            break;
        case SpeedTestPath::CHAIN:
            first = NodeType::FLIGHT_CONTROLLER;
            second = NodeType::BACKEND;
            break;
    }
    if (self == first)
    {
        return second;
    }
    if (self == second)
    {
        return first;
    }
    return std::nullopt;
}

/**
 * @brief Tell whether an end of a path sends its records (speedTestSends())
 * @param path The path
 * @return True when one end at least sends
 */
[[nodiscard]] constexpr bool speedTestPathSends(SpeedTestPath path)
{
    constexpr std::array<NodeType, 3> everyType{NodeType::FLIGHT_CONTROLLER,
                                                NodeType::GATEWAY,
                                                NodeType::BACKEND};
    return std::ranges::any_of(everyType, [path](NodeType type) {
        return speedTestPeer(type, path).has_value() && speedTestSends(type);
    });
}

static_assert(speedTestPathSends(SPEED_TEST_PATH),
              "no end of the path sends: the test would take nothing to count and report PASSED "
              "having tested nothing");

/**
 * @brief Get the name of a path, as the report writes it
 * @param path The path
 * @return "UART", "WIFI" or "CHAIN"
 */
[[nodiscard]] constexpr std::string_view speedTestPathName(SpeedTestPath path)
{
    switch (path)
    {
        case SpeedTestPath::UART:
            return "UART";
        case SpeedTestPath::WIFI:
            return "WIFI";
        case SpeedTestPath::CHAIN:
            break;
    }
    return "CHAIN";
}

} // namespace quadrille::datalink
