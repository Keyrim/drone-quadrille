#include "wifi/services/wifi_manager.hpp"

#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"
#include "wifi/models/wifi_config.hpp"
#include "wifi/models/wifi_status.hpp"
#include "wifi/services/abs_wifi_driver.hpp"
#include "wifi/services/abs_wifi_listener.hpp"
#include "wifi/types/wifi_state.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace quadrille::wifi
{

namespace
{

    constexpr std::uint32_t BITS_PER_OCTET = 8;
    constexpr std::uint32_t OCTET_MASK = 0xFF;

    /** @brief Get an octet of an IPv4 address: 3 is the first of the text, 0 the last */
    unsigned octet(std::uint32_t ipv4, std::uint32_t index)
    {
        return (ipv4 >> (index * BITS_PER_OCTET)) & OCTET_MASK;
    }

} // namespace

WifiManager::WifiManager(time::TimeManager &time,
                         diag::DiagManager &diag,
                         AbsWifiDriver &driver,
                         WifiConfig config)
    : m_logger(diag.createLogger("wifi")),
      m_driver(driver),
      m_config(config),
      m_rejoin(time.createTimeout<time::SystemClock, &WifiManager::rejoin>(*this))
{
}

bool WifiManager::init()
{
    if (m_config.ssid.empty())
    {
        m_logger.error() << "no SSID given: the Wi-Fi stays off";
        return true;
    }
    if (m_driver.start(*this) != AbsWifiDriver::StartResult::OK)
    {
        m_logger.error() << "the Wi-Fi of the chip did not start";
        return false;
    }
    m_logger.info() << "joining " << m_config.ssid;
    store({.state = WifiState::JOINING});
    m_driver.join(m_config);
    return true;
}

WifiStatus WifiManager::status() const
{
    WifiStatus status;
    std::uint32_t before = 0;
    std::uint32_t after = 0;
    do
    {
        before = m_sequence.load(std::memory_order_acquire);
        status.state = static_cast<WifiState>(m_state.load(std::memory_order_relaxed));
        status.ipv4 = m_ipv4.load(std::memory_order_relaxed);
        status.rssi = m_rssi.load(std::memory_order_relaxed);
        status.channel = m_channel.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        after = m_sequence.load(std::memory_order_relaxed);
    } while (before != after || (before & 1U) != 0);
    return status;
}

WifiManager::AddListenerResult WifiManager::addListener(AbsWifiListener &listener)
{
    if (m_listenerCount == MAX_LISTENERS)
    {
        return AddListenerResult::FULL;
    }
    m_listeners[m_listenerCount] = &listener;
    ++m_listenerCount;
    return AddListenerResult::OK;
}

void WifiManager::onConnected(std::uint32_t ipv4, std::int8_t rssi, std::uint8_t channel)
{
    if (status().state == WifiState::OFF)
    {
        return;
    }
    m_rejoin.stop();
    m_lastReason.reset();
    m_logger.info() << "connected: " << octet(ipv4, 3) << '.' << octet(ipv4, 2) << '.'
                    << octet(ipv4, 1) << '.' << octet(ipv4, 0) << ", channel "
                    << static_cast<unsigned>(channel) << ", signal " << static_cast<int>(rssi)
                    << " dBm";
    setStatus({.state = WifiState::CONNECTED, .ipv4 = ipv4, .rssi = rssi, .channel = channel});
}

void WifiManager::onDisconnected(std::uint16_t reason)
{
    const WifiState state = status().state;
    if (state == WifiState::OFF)
    {
        return;
    }
    // One line per run of the same reason: a join that keeps failing fills no log.
    if (m_lastReason != reason)
    {
        m_lastReason = reason;
        if (state == WifiState::CONNECTED)
        {
            m_logger.warning() << "the network is lost, reason " << reason;
        }
        else
        {
            m_logger.warning() << "the join failed, reason " << reason;
        }
    }
    m_rejoin.start(RECONNECT_DELAY);
    if (state == WifiState::CONNECTED)
    {
        setStatus({.state = WifiState::JOINING});
    }
}

void WifiManager::onAddressLost()
{
    if (status().state != WifiState::CONNECTED)
    {
        return;
    }
    m_logger.warning() << "the address is lost";
    setStatus({.state = WifiState::JOINING});
}

void WifiManager::rejoin()
{
    m_driver.join(m_config);
}

void WifiManager::setStatus(const WifiStatus &status)
{
    store(status);
    for (std::size_t i = 0; i < m_listenerCount; ++i)
    {
        m_listeners[i]->onWifiChanged(status);
    }
}

void WifiManager::store(const WifiStatus &status)
{
    // The writers are the driver and the time manager, rarely at once: the one that finds the
    // sequence odd waits for the other, a few instructions.
    std::uint32_t sequence = m_sequence.load(std::memory_order_relaxed);
    while ((sequence & 1U) != 0 || !m_sequence.compare_exchange_weak(sequence,
                                                                     sequence + 1,
                                                                     std::memory_order_acquire,
                                                                     std::memory_order_relaxed))
    {
        sequence = m_sequence.load(std::memory_order_relaxed);
    }
    m_state.store(static_cast<std::uint8_t>(status.state), std::memory_order_relaxed);
    m_ipv4.store(status.ipv4, std::memory_order_relaxed);
    m_rssi.store(status.rssi, std::memory_order_relaxed);
    m_channel.store(status.channel, std::memory_order_relaxed);
    m_sequence.store(sequence + 2, std::memory_order_release);
}

} // namespace quadrille::wifi
