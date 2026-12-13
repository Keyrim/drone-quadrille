#pragma once

#include "wifi/types/wifi_state.hpp"

#include <cstdint>

namespace quadrille::wifi
{

/** @brief The state of the Wi-Fi connection, with what is known once it is joined */
struct WifiStatus
{
    WifiState state{WifiState::OFF}; ///< Where the node is with the network
    std::uint32_t ipv4{0};           ///< The address of the node, in host order; 0 unless CONNECTED
    std::int8_t rssi{0};     ///< The signal when the network was joined, in dBm; 0 unless CONNECTED
    std::uint8_t channel{0}; ///< The channel of the network; 0 unless CONNECTED
};

} // namespace quadrille::wifi
