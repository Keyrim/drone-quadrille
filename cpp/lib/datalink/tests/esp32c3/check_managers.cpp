#include "check_managers.hpp"

#include "diag/esp32c3/usb_serial_jtag_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/esp32c3/esp_timer_clock_driver.hpp"
#include "time/services/time_manager.hpp"

#include <optional>

namespace quadrille::datalink
{
namespace
{

    /** @brief What the first call of startCheckManagers() gave; empty before it */
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): static, as on the board
    std::optional<CheckManagersResult> started;

} // namespace

time::TimeManager &checkTime()
{
    static time::EspTimerClockDriver systemDriver;
    static time::EspTimerClockDriver logicalDriver;
    static time::TimeManager timeManager{systemDriver, logicalDriver};
    return timeManager;
}

diag::DiagManager &checkDiag()
{
    static diag::UsbSerialJtagLogSink logSink;
    static diag::DiagManager diagManager{checkTime(), logSink};
    return diagManager;
}

CheckManagersResult startCheckManagers()
{
    if (!started.has_value())
    {
        // The diag reads the time of each log.
        const bool running = checkTime().init() && checkDiag().init();
        started = running ? CheckManagersResult::OK : CheckManagersResult::NOT_STARTED;
    }
    return *started;
}

} // namespace quadrille::datalink
