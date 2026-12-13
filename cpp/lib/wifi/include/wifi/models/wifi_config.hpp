#pragma once

#include <string_view>

namespace quadrille::wifi
{

/** @brief The Wi-Fi network to join, as the program gives it to WifiManager */
struct WifiConfig
{
    std::string_view ssid;     ///< The name of the network; empty leaves the Wi-Fi off
    std::string_view password; ///< The password of the network; never logged
};

} // namespace quadrille::wifi
