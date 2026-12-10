#pragma once

#include <cstdint>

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

/** @brief The longest wait of startCheckWifi() for CONNECTED, in milliseconds */
constexpr std::uint32_t WIFI_WAIT_MS = 30'000;

/**
 * @brief Start the Wi-Fi of the module: a WifiManager over EspWifiDriver, on the network of the
 *        configuration (QUADRILLE_WIFI_SSID and QUADRILLE_WIFI_PASSWORD), then wait for
 *        CONNECTED, WIFI_WAIT_MS at the most; prints the status, the address as ESP-IDF writes
 *        it, and the least stack the task of the default event loop of ESP-IDF, where the
 *        listeners run, has left free
 * @param time The time, started; must outlive the program
 * @param diag The logs, started; must outlive the program
 * @return true if the module connected within WIFI_WAIT_MS, with the address that ESP-IDF gives
 *         its station
 * @note Called once, from app_main(). The Wi-Fi keeps running once it returns, and joins again
 *       each time the network is lost.
 */
bool startCheckWifi(time::TimeManager &time, diag::DiagManager &diag);

} // namespace quadrille::wifi
