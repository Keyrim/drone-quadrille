#pragma once

#include "diag/services/logger.hpp"
#include "wifi/models/wifi_config.hpp"
#include "wifi/services/abs_wifi_driver.hpp"

#include <esp_event.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::wifi
{

class AbsWifiDriverListener;

/**
 * @brief The Wi-Fi of the Wi-Fi module, over ESP-IDF: a station of the network, addressed by
 *        DHCP, its power save off
 * @note The Wi-Fi of ESP-IDF belongs to this class: one object, made at start-up, never
 *       destroyed. start() makes the network interface, the default event loop and the Wi-Fi of
 *       ESP-IDF, which allocate their buffers then; the Wi-Fi and lwIP also allocate for each
 *       packet, inside their own code.
 * @note The listener is called from the task of the default event loop of ESP-IDF only: the
 *       events of the station (disconnected) and of IP (an address got, or lost) are handled
 *       there.
 * @note The NVS of ESP-IDF is not used: sdkconfig.defaults of the node tells the Wi-Fi and the
 *       radio not to, so the settings of a join stay in RAM and the radio is calibrated in full at
 *       each start.
 */
class EspWifiDriver final : public AbsWifiDriver
{
  public:
    /** @brief The longest SSID the chip takes, in bytes */
    static constexpr std::size_t MAX_SSID_SIZE = 32;

    /** @brief The longest password the chip takes, in bytes: a passphrase of 8 to 63 characters,
     *         or a key of 64 hexadecimal digits */
    static constexpr std::size_t MAX_PASSWORD_SIZE = 64;

  public:
    /**
     * @brief Constructor; nothing of ESP-IDF is touched
     * @param diag The logs, for the failures of start(), a join refused that cannot be told, and
     *        the stack left at a join, when it is a new low; must outlive the driver
     */
    explicit EspWifiDriver(diag::DiagManager &diag);

    /** @brief Never destroyed: lives as long as the program */
    ~EspWifiDriver() override = default;

    EspWifiDriver(const EspWifiDriver &) = delete;
    EspWifiDriver(EspWifiDriver &&) = delete;
    EspWifiDriver &operator=(const EspWifiDriver &) = delete;
    EspWifiDriver &operator=(EspWifiDriver &&) = delete;

  public:
    /**
     * @brief Start the network interface, the default event loop and the Wi-Fi of ESP-IDF, as a
     *        station with DHCP and no power save, then handle its events
     * @note Called once, at start-up. The default event loop may be made already. The events are
     *       handled from the end of a start that succeeded only: a start that fails calls nothing,
     *       and logs which step failed, with the error of ESP-IDF.
     * @param listener Told what happens to the connection, from the task of the default event loop
     * @return OK if the Wi-Fi runs, else FAILED
     */
    [[nodiscard]] StartResult start(AbsWifiDriverListener &listener) override;

    /**
     * @brief Set the network of the station, then ask the chip to connect to it
     * @note A network with a password is joined with WPA2 at the least; an empty password joins
     *       an open network only. A join that ESP-IDF refuses before the chip tries it (an SSID or
     *       a password too long for the chip, or an error of esp_wifi_set_config() or of
     *       esp_wifi_connect()) is told as a disconnection, from the task of the default event
     *       loop: its reason is the esp_err_t of the refusal on 16 bits, 0x101 and above, or 0xFFFF
     *       for ESP_FAIL, where the reasons of the chip are below 256. Called once start()
     *       succeeded.
     * @note Logs in debug the name of the calling task and the least stack it has left free, in
     *       bytes, read once the calls of the join are done: at the first join, then only when
     *       that stack is lower than at every join before.
     * @param config The network; read before join() returns
     */
    void join(const WifiConfig &config) override;

  private:
    /** @brief The entry of the handlers of the events, in the task of the default event loop */
    static void OnEvent(void *driver, esp_event_base_t base, std::int32_t id, void *data);

    /** @brief Tell the listener the event of ESP-IDF */
    void handle(esp_event_base_t base, std::int32_t id, const void *data);

    /** @brief Log a step of start() that failed, with the error of ESP-IDF */
    void logFailure(const char *step, esp_err_t error);

  private:
    diag::Logger m_logger;
    /** @brief Written by start() before the handlers are registered; read in the event task */
    AbsWifiDriverListener *m_listener{nullptr};
    /** @brief The reason of the last join refused: written by join(), read in the event task */
    std::atomic<std::uint16_t> m_refusal{0};
    /** @brief The least stack left, in bytes, of every join so far; the first join is below it */
    std::atomic<std::uint32_t> m_lowestStackLeft{std::numeric_limits<std::uint32_t>::max()};
};

} // namespace quadrille::wifi
