#include "wifi/services/wifi_manager.hpp"

#include "diag/services/diag_manager.hpp"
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

void WifiManager::Write(Copy &copy, const WifiStatus &status)
{
    copy.state.store(static_cast<std::uint8_t>(status.state), std::memory_order_relaxed);
    copy.ipv4.store(status.ipv4, std::memory_order_relaxed);
    copy.rssi.store(status.rssi, std::memory_order_relaxed);
    copy.channel.store(status.channel, std::memory_order_relaxed);
}

WifiManager::WifiManager(time::Clocks clocks,
                         diag::DiagManager &diag,
                         AbsWifiDriver &driver,
                         WifiConfig config)
    : m_logger(diag.createLogger("wifi")),
      m_driver(driver),
      m_config(config),
      m_rejoin(clocks.system, [this](act::timer::Timer::StartId start) { rejoin(start); })
{
}

bool WifiManager::init()
{
    if (m_config.ssid.empty())
    {
        m_logger.error() << "no SSID given: the Wi-Fi stays off";
        return true;
    }
    // Before the driver starts: after this, its task is the only writer.
    setStatus({.state = WifiState::JOINING});
    if (m_driver.start(*this) != AbsWifiDriver::StartResult::OK)
    {
        // The driver logged why (CPP-18).
        setStatus({});
        return false;
    }
    m_logger.info() << "joining " << m_config.ssid;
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
        // The copy the writer is not changing: the parity of the sequence says which.
        before = m_sequence.load(std::memory_order_acquire);
        const Copy &copy = m_copies[before & 1U];
        status.state = static_cast<WifiState>(copy.state.load(std::memory_order_relaxed));
        status.ipv4 = copy.ipv4.load(std::memory_order_relaxed);
        status.rssi = copy.rssi.load(std::memory_order_relaxed);
        status.channel = copy.channel.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        after = m_sequence.load(std::memory_order_relaxed);
    } while (before != after);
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
    m_wasConnected = true;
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
        if (m_wasConnected)
        {
            m_logger.warning() << "the network is lost, reason " << reason;
        }
        else
        {
            m_logger.warning() << "the join failed, reason " << reason;
        }
    }
    m_wasConnected = false;
    m_rejoin.startOnce(RECONNECT_DELAY);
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

void WifiManager::rejoin(act::timer::Timer::StartId start)
{
    // A call that the pass took before the timer was stopped or started again: dropped. What is
    // left is the window between this check and the join (docs/architecture/components/wifi.md).
    if (!m_rejoin.isCurrent(start))
    {
        return;
    }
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
    // A latch of two copies, for one writer (the contract of init()): the sequence is odd while
    // copy 0 is changed, so the readers use copy 1, and even while copy 1 is changed, so they use
    // copy 0. A reader that preempts the writer finds a stable copy and never waits for it.
    // The first bump releases: the writer of the previous status may be another task (init()), and
    // a reader that sees this bump must see that status in copy 1.
    const std::uint32_t sequence = m_sequence.load(std::memory_order_relaxed);
    m_sequence.store(sequence + 1, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_release);
    Write(m_copies[0], status);
    std::atomic_thread_fence(std::memory_order_release);
    m_sequence.store(sequence + 2, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    Write(m_copies[1], status);
    std::atomic_thread_fence(std::memory_order_release);
}

} // namespace quadrille::wifi
