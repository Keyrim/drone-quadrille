#pragma once

#include <cstdint>

namespace quadrille::wifi
{

/** @brief Where the node is with the Wi-Fi network */
enum class WifiState : std::uint8_t
{
    OFF,       ///< Not started: no SSID given, or the driver did not start
    JOINING,   ///< Joining the network, or joining it again: no address
    CONNECTED, ///< Joined, with an address
};

} // namespace quadrille::wifi
