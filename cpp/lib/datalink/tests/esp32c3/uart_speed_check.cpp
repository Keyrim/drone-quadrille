// The speed test of the path UART on the Wi-Fi module: the speed test of the module
// (module_speed_test.hpp) over EspUartLink, against the flight controller board.

#include "datalink_check.hpp"
#include "module_speed_test.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/esp32c3/esp_uart_link.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::datalink
{

bool runUartSpeedTest(time::Clocks clocks)
{
    // Static, never destroyed: the link keeps running once the test is over. Made at the call, so
    // that a program that runs another check of a link does not hold it.
    static EspUartLink link{SPEED_TEST_BAUD};
    return runModuleSpeedTest(
        clocks,
        link,
        []() -> std::uint32_t { return link.minimumFreeStackBytes(); },
        SpeedTestPath::UART,
        UART_TIMING,
        SPEED_TEST_BAUD,
        MAX_IN_FLIGHT_PER_NEIGHBOUR,
        0);
}

} // namespace quadrille::datalink
