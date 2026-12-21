// The check of the Wi-Fi on the module: a WifiManager over EspWifiDriver joins the network of the
// configuration, whose values are in the header that quadrille_wifi_values() makes for this
// library (docs/process/build.md#configuration).

#include "wifi_check.hpp"

#include "wifi/esp32c3/esp_wifi_driver.hpp"
#include "wifi/models/wifi_config.hpp"
#include "wifi/models/wifi_status.hpp"
#include "wifi/services/wifi_manager.hpp"
#include "wifi/types/wifi_state.hpp"
#include "wifi/wifi_values.hpp"

#include <esp_netif.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <array>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>

namespace quadrille::wifi
{
namespace
{

    /** @brief How often the status is read while the module joins, in milliseconds */
    constexpr std::uint32_t POLL_MS = 100;

    /** @brief The name ESP-IDF gives the task of its default event loop */
    constexpr const char *EVENT_TASK_NAME = "sys_evt";

    /** @brief The key ESP-IDF gives the network interface of its default station */
    constexpr const char *STATION_KEY = "WIFI_STA_DEF";

    /** @brief The longest IPv4 address as text, with its '\0' */
    constexpr std::size_t ADDRESS_TEXT_SIZE = 16;

    constexpr std::uint32_t BITS_PER_OCTET = 8;
    constexpr std::uint32_t OCTET_MASK = 0xFF;

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): static, as on the board;
    // made by startCheckWifi(), given the diag, and never destroyed: the Wi-Fi keeps running.
    std::optional<EspWifiDriver> driver;
    std::optional<WifiManager> manager;
    // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

    /** @brief Get an octet of an IPv4 address: 3 is the first of the text, 0 the last */
    unsigned octet(std::uint32_t ipv4, std::uint32_t index)
    {
        return (ipv4 >> (index * BITS_PER_OCTET)) & OCTET_MASK;
    }

    /** @brief Get the name of a state */
    const char *stateName(WifiState state)
    {
        switch (state)
        {
            case WifiState::OFF:
                return "OFF";
            case WifiState::JOINING:
                return "JOINING";
            case WifiState::CONNECTED:
                return "CONNECTED";
        }
        return "?";
    }

    /** @brief Whether an address in host order is the one of the station that ESP-IDF gives,
     *         compared as text: written by ESP-IDF, with no order of bytes to get wrong */
    bool isAddressOfStation(std::uint32_t ipv4)
    {
        esp_netif_t *const station = esp_netif_get_handle_from_ifkey(STATION_KEY);
        esp_netif_ip_info_t info{};
        std::array<char, ADDRESS_TEXT_SIZE> expected{};
        if (station == nullptr || esp_netif_get_ip_info(station, &info) != ESP_OK ||
            esp_ip4addr_ntoa(&info.ip, expected.data(), static_cast<int>(expected.size())) ==
                nullptr)
        {
            std::printf("wifi: the address of ESP-IDF cannot be read  FAILED\n");
            return false;
        }
        std::array<char, ADDRESS_TEXT_SIZE> actual{};
        std::snprintf(actual.data(),
                      actual.size(),
                      "%u.%u.%u.%u",
                      octet(ipv4, 3),
                      octet(ipv4, 2),
                      octet(ipv4, 1),
                      octet(ipv4, 0));
        const bool same = std::strcmp(actual.data(), expected.data()) == 0;
        std::printf("wifi: address of ESP-IDF %s  %s\n", expected.data(), same ? "ok" : "FAILED");
        return same;
    }

} // namespace

bool startCheckWifi(time::Clocks clocks, diag::DiagManager &diag)
{
    driver.emplace(diag);
    manager.emplace(clocks,
                    diag,
                    *driver,
                    WifiConfig{.ssid = WIFI_SSID, .password = WIFI_PASSWORD});
    if (!manager->init())
    {
        std::printf("wifi: init FAILED\n");
        return false;
    }

    // Until it connects, or it stays OFF: no SSID was given.
    std::uint32_t waitedMs = 0;
    WifiStatus status = manager->status();
    while (status.state == WifiState::JOINING && waitedMs < WIFI_WAIT_MS)
    {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        waitedMs += POLL_MS;
        status = manager->status();
    }

    const bool connected = status.state == WifiState::CONNECTED;
    std::printf("wifi: %s %u.%u.%u.%u, signal %d dBm, channel %u, after %" PRIu32 " ms  %s\n",
                stateName(status.state),
                octet(status.ipv4, 3),
                octet(status.ipv4, 2),
                octet(status.ipv4, 1),
                octet(status.ipv4, 0),
                static_cast<int>(status.rssi),
                static_cast<unsigned>(status.channel),
                waitedMs,
                connected ? "ok" : "FAILED");
    const bool addressRight = connected && isAddressOfStation(status.ipv4);
    const TaskHandle_t eventTask = xTaskGetHandle(EVENT_TASK_NAME);
    if (eventTask != nullptr)
    {
        std::printf("wifi: eventStackLeftBytes %u\n",
                    static_cast<unsigned>(uxTaskGetStackHighWaterMark(eventTask)));
    }
    return connected && addressRight;
}

} // namespace quadrille::wifi
