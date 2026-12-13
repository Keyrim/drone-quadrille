#pragma once

#include "wifi/models/wifi_config.hpp"
#include "wifi/services/abs_wifi_driver.hpp"
#include "wifi/services/abs_wifi_driver_listener.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace quadrille::wifi
{

/** @brief A Wi-Fi driver for the tests: records the starts and the joins, and lets the test play
 *         the chip through the listener */
class FakeWifiDriver : public AbsWifiDriver
{
  public:
    /** @brief A join asked: the network, copied */
    struct Join
    {
        std::string ssid;
        std::string password;
    };

    [[nodiscard]] StartResult start(AbsWifiDriverListener &listener) override
    {
        ++starts;
        m_listener = &listener;
        return startResult;
    }

    void join(const WifiConfig &config) override
    {
        joins.push_back({std::string{config.ssid}, std::string{config.password}});
    }

    /** @brief Tell the manager the node got an address */
    void connected(std::uint32_t ipv4, std::int8_t rssi, std::uint8_t channel)
    {
        m_listener->onConnected(ipv4, rssi, channel);
    }

    /** @brief Tell the manager the node is disconnected */
    void disconnected(std::uint16_t reason)
    {
        m_listener->onDisconnected(reason);
    }

    /** @brief Tell the manager the node lost its address */
    void addressLost()
    {
        m_listener->onAddressLost();
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    std::size_t starts{0};                    ///< How many times start() was called
    std::vector<Join> joins;                  ///< The joins asked, in order

  private:
    AbsWifiDriverListener *m_listener{nullptr};
};

} // namespace quadrille::wifi
