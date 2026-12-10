#pragma once

#include "diag/services/logger.hpp"
#include "time/services/timeout.hpp"
#include "time/types/clocks.hpp"
#include "wifi/models/wifi_config.hpp"
#include "wifi/models/wifi_status.hpp"
#include "wifi/services/abs_wifi_driver_listener.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::time
{
class TimeManager;
} // namespace quadrille::time

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::wifi
{

class AbsWifiDriver;
class AbsWifiListener;

/**
 * @brief The connection of a node to the Wi-Fi network: joined, kept, and its state told
 *        (docs/architecture/components/wifi.md)
 * @note The driver and the time manager call it from their own tasks: status() is consistent
 *       from any task, and the listeners are called in the context that learned the change.
 */
class WifiManager : public act::foundation::AbsManager, private AbsWifiDriverListener
{
  public:
    /** @brief Why addListener() failed */
    enum class AddListenerResult : std::uint8_t
    {
        OK,   ///< The listener is told each change from now on
        FULL, ///< MAX_LISTENERS listeners are added already
    };

    /** @brief How many listeners addListener() takes */
    static constexpr std::size_t MAX_LISTENERS = 2;

    /** @brief The wait from a disconnection to the next join */
    static constexpr time::Duration RECONNECT_DELAY = std::chrono::seconds(1);

  public:
    /**
     * @brief Constructor
     * @param time The time: its system clock times the rejoin; must outlive the manager
     * @param diag The logs; must outlive the manager
     * @param driver The Wi-Fi of the chip; must outlive the manager
     * @param config The network to join; the strings it views must outlive the manager
     */
    WifiManager(time::TimeManager &time,
                diag::DiagManager &diag,
                AbsWifiDriver &driver,
                WifiConfig config);

    /** @brief Nothing special */
    ~WifiManager() override = default;

  public:
    /**
     * @brief Start the driver and join the network
     * @note An empty SSID logs an error and leaves the Wi-Fi off: the state stays OFF, and init()
     *       succeeds. The listeners are not told the first JOINING: they read status().
     * @return true unless the driver failed to start
     */
    bool init() override;

    /**
     * @brief Get the status of the connection
     * @note Callable from any task, never from an interrupt. The four values are from the same
     *       moment. Nothing is allocated.
     * @return The status
     */
    [[nodiscard]] WifiStatus status() const;

    /**
     * @brief Add a listener, told each change of the status
     * @note At start-up, before init(), from one thread. A listener added is never removed, and
     *       must outlive the manager.
     * @param listener The listener to add
     * @return OK if it is added, else why not
     */
    [[nodiscard]] AddListenerResult addListener(AbsWifiListener &listener);

  private:
    void onConnected(std::uint32_t ipv4, std::int8_t rssi, std::uint8_t channel) override;
    void onDisconnected(std::uint16_t reason) override;
    void onAddressLost() override;

    /** @brief Called by the countdown RECONNECT_DELAY after a disconnection: join again */
    void rejoin();

    /** @brief Publish a new status, and tell the listeners */
    void setStatus(const WifiStatus &status);

    /** @brief Write the status in the words that status() reads, as a whole */
    void store(const WifiStatus &status);

  private:
    diag::Logger m_logger;
    AbsWifiDriver &m_driver;
    WifiConfig m_config;
    time::Timeout m_rejoin;
    std::array<AbsWifiListener *, MAX_LISTENERS> m_listeners{};
    std::size_t m_listenerCount{0};
    /** @brief The reason of the run of failures being logged; none after a join succeeds */
    std::optional<std::uint16_t> m_lastReason;

    /** @brief The status, as a sequence lock: odd while a writer changes the words */
    std::atomic<std::uint32_t> m_sequence{0};
    std::atomic<std::uint8_t> m_state{static_cast<std::uint8_t>(WifiState::OFF)};
    std::atomic<std::uint32_t> m_ipv4{0};
    std::atomic<std::int8_t> m_rssi{0};
    std::atomic<std::uint8_t> m_channel{0};
};

} // namespace quadrille::wifi
