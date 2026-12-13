// The board check of the Wi-Fi module: runs the check of every library on the real chip, one
// after the other, and prints each result next to the value expected, on the USB serial port.
// After the check of time, the checks of datalink run by the path of the speed test, set in
// speed_test_settings.hpp: on UART, the check in memory, then the speed test of the UART link,
// against the flight controller board running its test program; on WIFI, the Wi-Fi joined, the
// speed test over UDP, against the ground running ground-speed-check; on CHAIN, the Wi-Fi joined,
// the relay between the two. A speed test whose peers never come prints so, and fails.

#include "check_managers.hpp"
#include "datalink_check.hpp"
#include "speed_test_settings.hpp"
#include "time_check.hpp"
#include "wifi_check.hpp"

#include <cstdio>
#include <string_view>

namespace
{

using quadrille::datalink::SPEED_TEST_PATH;
using quadrille::datalink::SpeedTestPath;

/**
 * @brief Run the checks of datalink of the path of the speed test, each whatever the result of
 *        the one before, but a test over the Wi-Fi, which needs it joined. Only the objects of the
 *        path are linked: a check of another path is not called
 * @return true if every check run passed
 */
bool runPathChecks()
{
    if constexpr (SPEED_TEST_PATH == SpeedTestPath::UART)
    {
        const bool datalinkPassed = quadrille::datalink::runBoardCheck();
        const bool speedPassed = quadrille::datalink::runUartSpeedTest();
        return datalinkPassed && speedPassed;
    }
    else
    {
        // Its 100 KB of static memory would leave the Wi-Fi too little heap.
        std::printf("datalink: the check in memory runs on the path UART only: left out\n");
        if (quadrille::datalink::startCheckManagers() !=
            quadrille::datalink::CheckManagersResult::OK)
        {
            std::printf("board check: the time or the logs of the checks did not start  FAILED\n");
            return false;
        }
        // The Wi-Fi first: it starts lwIP, which EspUdpLink needs.
        if (!quadrille::wifi::startCheckWifi(quadrille::datalink::checkTime(),
                                             quadrille::datalink::checkDiag()))
        {
            std::printf("board check: no Wi-Fi, the test of the path does not run  FAILED\n");
            return false;
        }
        if constexpr (SPEED_TEST_PATH == SpeedTestPath::WIFI)
        {
            return quadrille::datalink::runUdpSpeedTest();
        }
        else
        {
            return quadrille::datalink::runRelay();
        }
    }
}

} // namespace

extern "C" void app_main()
{
    const std::string_view path = quadrille::datalink::speedTestPathName(SPEED_TEST_PATH);
    std::printf("board check: start, path %.*s\n", static_cast<int>(path.size()), path.data());
    // Each check runs, whatever the result of the one before.
    const bool timePassed = quadrille::time::runBoardCheck();
    const bool pathPassed = runPathChecks();
    std::printf("board check: %s\n", timePassed && pathPassed ? "PASSED" : "FAILED");
}
