#include "wifi/esp32c3/esp_wifi_driver.hpp"

#include "diag/services/diag_manager.hpp"
#include "wifi/models/wifi_config.hpp"
#include "wifi/services/abs_wifi_driver.hpp"
#include "wifi/services/abs_wifi_driver_listener.hpp"

#include <esp_err.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace quadrille::wifi
{

namespace
{

    /** @brief The base of the events of this driver, posted to the default event loop so that
     *         the listener is told from its task */
    constexpr esp_event_base_t DRIVER_EVENT = "quadrille-wifi";

    /** @brief The event of a join refused by ESP-IDF: its reason is in m_refusal */
    constexpr std::int32_t JOIN_REFUSED = 0;

    /** @brief An event of ESP-IDF that the driver handles */
    struct Subscription
    {
        esp_event_base_t base; ///< The base of the event
        std::int32_t id;       ///< The event in its base
    };

    /** @brief How many events the driver handles */
    constexpr std::size_t SUBSCRIPTION_COUNT = 4;

} // namespace

EspWifiDriver::EspWifiDriver(diag::DiagManager &diag)
    : m_logger(diag.createLogger("esp-wifi"))
{
}

EspWifiDriver::StartResult EspWifiDriver::start(AbsWifiDriverListener &listener)
{
    // The NVS of ESP-IDF is not initialised: sdkconfig.defaults turns off its use by the Wi-Fi
    // (CONFIG_ESP_WIFI_NVS_ENABLED) and by the radio (CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE).
    esp_err_t error = esp_netif_init();
    if (error != ESP_OK)
    {
        logFailure("esp_netif_init()", error);
        return StartResult::FAILED;
    }
    // A loop made already by another part of the program is the one to use.
    error = esp_event_loop_create_default();
    if (error != ESP_OK && error != ESP_ERR_INVALID_STATE)
    {
        logFailure("esp_event_loop_create_default()", error);
        return StartResult::FAILED;
    }
    // A station with DHCP; ESP-IDF stops the program if it cannot make it.
    if (esp_netif_create_default_wifi_sta() == nullptr)
    {
        logFailure("esp_netif_create_default_wifi_sta()", ESP_FAIL);
        return StartResult::FAILED;
    }
    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    error = esp_wifi_init(&init);
    if (error != ESP_OK)
    {
        logFailure("esp_wifi_init()", error);
        return StartResult::FAILED;
    }
    error = esp_wifi_set_mode(WIFI_MODE_STA);
    if (error != ESP_OK)
    {
        logFailure("esp_wifi_set_mode()", error);
        return StartResult::FAILED;
    }
    error = esp_wifi_start();
    if (error != ESP_OK)
    {
        logFailure("esp_wifi_start()", error);
        return StartResult::FAILED;
    }
    // By default the station sleeps between the beacons of the access point, which delays a frame
    // to it by up to a beacon interval, about 100 ms (docs/hardware/hardware.md#wi-fi-module).
    error = esp_wifi_set_ps(WIFI_PS_NONE);
    if (error != ESP_OK)
    {
        logFailure("esp_wifi_set_ps()", error);
        return StartResult::FAILED;
    }

    // The events last: no event is handled, so the listener is never called, unless the start
    // succeeds. A handler that cannot be registered takes back the ones before it.
    m_listener = &listener;
    const std::array<Subscription, SUBSCRIPTION_COUNT> subscriptions{{
        {.base = WIFI_EVENT, .id = WIFI_EVENT_STA_DISCONNECTED},
        {.base = IP_EVENT, .id = IP_EVENT_STA_GOT_IP},
        {.base = IP_EVENT, .id = IP_EVENT_STA_LOST_IP},
        {.base = DRIVER_EVENT, .id = JOIN_REFUSED},
    }};
    std::array<esp_event_handler_instance_t, SUBSCRIPTION_COUNT> handlers{};
    for (std::size_t i = 0; i < subscriptions.size(); ++i)
    {
        error = esp_event_handler_instance_register(subscriptions[i].base,
                                                    subscriptions[i].id,
                                                    &EspWifiDriver::OnEvent,
                                                    this,
                                                    &handlers[i]);
        if (error != ESP_OK)
        {
            for (std::size_t j = 0; j < i; ++j)
            {
                esp_event_handler_instance_unregister(subscriptions[j].base,
                                                      subscriptions[j].id,
                                                      handlers[j]);
            }
            logFailure("esp_event_handler_instance_register()", error);
            return StartResult::FAILED;
        }
    }
    return StartResult::OK;
}

void EspWifiDriver::join(const WifiConfig &config)
{
    esp_err_t error = ESP_OK;
    if (config.ssid.size() > MAX_SSID_SIZE)
    {
        error = ESP_ERR_WIFI_SSID;
    }
    else if (config.password.size() > MAX_PASSWORD_SIZE)
    {
        error = ESP_ERR_WIFI_PASSWORD;
    }
    else
    {
        // Zero first: a value shorter than its field ends with a '\0', and the rest of the
        // settings are the defaults of ESP-IDF.
        wifi_config_t station{};
        std::memcpy(station.sta.ssid, config.ssid.data(), config.ssid.size());
        std::memcpy(station.sta.password, config.password.data(), config.password.size());
        station.sta.threshold.authmode =
            config.password.empty() ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
        // WPA3, when the access point offers it, by either way of deriving its key.
        station.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
        error = esp_wifi_set_config(WIFI_IF_STA, &station);
        if (error == ESP_OK)
        {
            error = esp_wifi_connect();
        }
    }
    if (error != ESP_OK)
    {
        // Told from the task of the loop, as every outcome of a join. An event with no data:
        // ESP-IDF allocates nothing to post it. Not posted, the refusal is never told, and the
        // manager never joins again: logged.
        m_refusal.store(static_cast<std::uint16_t>(error));
        const esp_err_t posted = esp_event_post(DRIVER_EVENT, JOIN_REFUSED, nullptr, 0, 0);
        if (posted != ESP_OK)
        {
            m_logger.error() << "a join refused (" << esp_err_to_name(error)
                             << ") could not be told: " << esp_err_to_name(posted);
        }
    }
    // Read once the calls of the join, and the log of a refusal, are done: the least stack the
    // calling task has left free, in bytes on ESP-IDF (docs/architecture/components/wifi.md#risks).
    // Logged at a new low only: the rejoin comes about once a second while the network is away,
    // and a line each time would fill the sink of the ground.
    const auto stackLeft = static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
    std::uint32_t lowest = m_lowestStackLeft.load();
    while (stackLeft < lowest && !m_lowestStackLeft.compare_exchange_weak(lowest, stackLeft))
    {
    }
    if (stackLeft < lowest)
    {
        m_logger.debug() << "join from task " << pcTaskGetName(nullptr) << ", stack left "
                         << stackLeft << " bytes";
    }
}

void EspWifiDriver::OnEvent(void *driver, esp_event_base_t base, std::int32_t id, void *data)
{
    static_cast<EspWifiDriver *>(driver)->handle(base, id, data);
}

void EspWifiDriver::handle(esp_event_base_t base, std::int32_t id, const void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED)
    {
        const auto &event = *static_cast<const wifi_event_sta_disconnected_t *>(data);
        m_listener->onDisconnected(event.reason);
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP)
    {
        const auto &event = *static_cast<const ip_event_got_ip_t *>(data);
        // The signal and the channel of this moment; 0 if the chip cannot tell them.
        wifi_ap_record_t accessPoint{};
        if (esp_wifi_sta_get_ap_info(&accessPoint) != ESP_OK)
        {
            accessPoint = {};
        }
        // lwIP keeps the address in network order, its first octet first in memory: read octet by
        // octet. Not esp_netif_htonl(): it swaps nothing only when esp_netif_ip_addr.h comes before
        // any header of lwIP (lwIP's own htonl() does swap), as here through esp_netif.h; under ISO
        // C++, <machine/endian.h> then defines no BYTE_ORDER.
        const esp_ip4_addr_t &address = event.ip_info.ip;
        m_listener->onConnected(esp_netif_ip4_makeu32(esp_ip4_addr1(&address),
                                                      esp_ip4_addr2(&address),
                                                      esp_ip4_addr3(&address),
                                                      esp_ip4_addr4(&address)),
                                accessPoint.rssi,
                                accessPoint.primary);
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP)
    {
        m_listener->onAddressLost();
    }
    else if (base == DRIVER_EVENT && id == JOIN_REFUSED)
    {
        m_listener->onDisconnected(m_refusal.load());
    }
}

void EspWifiDriver::logFailure(const char *step, esp_err_t error)
{
    m_logger.error() << step << " failed: " << esp_err_to_name(error);
}

} // namespace quadrille::wifi
