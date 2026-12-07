#pragma once

#include <cstdint>
#include <string_view>

namespace quadrille::datalink
{

/** @brief The program that runs a node */
enum class NodeType : std::uint8_t
{
    FLIGHT_CONTROLLER, ///< The program of the flight controller, on the drone
    GATEWAY,           ///< The program of the Wi-Fi module, on the drone
    BACKEND            ///< The program of the ground, on the laptop
};

/**
 * @brief The name of a program, as it is written in the logs
 * @param type The type of node
 * @return "flight-controller", "gateway" or "backend"
 */
[[nodiscard]] std::string_view nodeTypeName(NodeType type);

} // namespace quadrille::datalink
