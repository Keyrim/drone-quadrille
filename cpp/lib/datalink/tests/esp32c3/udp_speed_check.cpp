// The speed test of the path WIFI on the Wi-Fi module: the speed test of the module
// (module_speed_test.hpp) over EspUdpLink, on the port of the discovery, against the ground.

#include "check_managers.hpp"
#include "datalink_check.hpp"
#include "module_speed_test.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/link_timings.hpp"
#include "datalink/esp32c3/esp_udp_link.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::datalink
{

bool runUdpSpeedTest(time::Clocks clocks)
{
    // Static, never destroyed: the link keeps running once the test is over. Made at the call, so
    // that a program that runs another check of a link does not hold it.
    static EspUdpLink link{checkDiag(clocks), QUADRILLE_DATALINK_PORT, SPEED_TEST_DATAGRAM_SIZE};
    // No UART on the path: no theoretical throughput.
    return runModuleSpeedTest(
        clocks,
        link,
        []() -> std::uint32_t { return link.minimumFreeStackBytes(); },
        SpeedTestPath::WIFI,
        UDP_TIMING,
        0,
        SPEED_TEST_UDP_WINDOW,
        SPEED_TEST_DATAGRAM_SIZE);
}

} // namespace quadrille::datalink
