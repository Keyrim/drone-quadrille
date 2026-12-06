// gateway: carries the drone data between the flight controller and the Wi-Fi network.

#include "diag/esp32c3/usb_serial_jtag_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/esp32c3/esp_timer_clock_driver.hpp"
#include "time/services/time_manager.hpp"

namespace
{

// The program lives as long as the module runs: its objects are static.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::EspTimerClockDriver systemClockDriver;
quadrille::time::EspTimerClockDriver logicalClockDriver;
quadrille::time::TimeManager timeManager{systemClockDriver, logicalClockDriver};
quadrille::diag::UsbSerialJtagLogSink logSink;
quadrille::diag::DiagManager diagManager{timeManager, logSink};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

} // namespace

extern "C" void app_main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21).
    if (!timeManager.init() || !diagManager.init())
    {
        return;
    }
    diagManager.rootLogger().info() << "gateway started";
}
