#pragma once

#include "diag/services/logger.hpp"
#include "time/types/clocks.hpp"
#include "wifi/models/wifi_config.hpp"
#include "wifi/models/wifi_status.hpp"
#include "wifi/services/abs_wifi_driver_listener.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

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
 * @note One writer at a time: init() writes the status before it starts the driver, and again
 *       after a driver that failed to start, which then calls nothing; else, once the driver is
 *       started, only the callbacks of the driver do, all from one task (on the Wi-Fi module, the
 *       event loop of ESP-IDF). status() is consistent from any task, of any priority, and never
 *       waits. The listeners are called in the task of init() for the first JOINING, and for the
 *       OFF of a driver that failed to start; then in the task of the driver. The rejoin runs in
 *       the thread of the timer manager of the system clock.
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
    static constexpr act::os::Clock::duration RECONNECT_DELAY = std::chrono::seconds(1);

  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers: the system clock times the rejoin; they outlive the manager
     * @param diag The logs; must outlive the manager
     * @param driver The Wi-Fi of the chip; must outlive the manager
     * @param config The network to join; the strings it views must outlive the manager
     */
    WifiManager(time::Clocks clocks,
                diag::DiagManager &diag,
                AbsWifiDriver &driver,
                WifiConfig config);

    /** @brief Nothing special */
    ~WifiManager() override = default;

  public:
    /**
     * @brief Start the driver and join the network
     * @note An empty SSID logs an error and leaves the Wi-Fi off: the state stays OFF, and init()
     *       succeeds. Else the state goes JOINING and the listeners are told, before the driver
     *       starts. A driver that fails to start brings the state back to OFF, told too.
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

    /**
     * @brief Called by the timer RECONNECT_DELAY after a disconnection, in the thread of the timer
     *        manager: join again, unless the timer was stopped or started again since
     * @param start The number of the start that gave the call
     */
    void rejoin(act::timer::Timer::StartId start);

    /** @brief Publish a new status, and tell the listeners */
    void setStatus(const WifiStatus &status);

    /** @brief Write the status in the two copies that status() reads, as a whole; one writer */
    void store(const WifiStatus &status);

  private:
    diag::Logger m_logger;
    AbsWifiDriver &m_driver;
    WifiConfig m_config;
    std::array<AbsWifiListener *, MAX_LISTENERS> m_listeners{};
    std::size_t m_listenerCount{0};
    /** @brief The reason of the run of failures being logged; none after a join succeeds */
    std::optional<std::uint16_t> m_lastReason;

    /** @brief Whether the last join succeeded and no disconnection came since: a disconnection
     *         is then a network lost, not a join failed */
    bool m_wasConnected{false};

    /** @brief One copy of the status, in atomic words that are written and read as a whole */
    struct Copy
    {
        std::atomic<std::uint8_t> state{static_cast<std::uint8_t>(WifiState::OFF)};
        std::atomic<std::uint32_t> ipv4{0};
        std::atomic<std::int8_t> rssi{0};
        std::atomic<std::uint8_t> channel{0};
    };

    /** @brief Write a status in a copy */
    static void Write(Copy &copy, const WifiStatus &status);

    /** @brief The status, as a latch: the readers use the copy of the parity of the sequence */
    std::atomic<std::uint32_t> m_sequence{0};
    std::array<Copy, 2> m_copies;

    /** @brief RECONNECT_DELAY, on the system clock; the last member, so that it is destroyed first
     */
    act::timer::Timer m_rejoin;
};

} // namespace quadrille::wifi
