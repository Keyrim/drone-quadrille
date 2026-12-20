#include "check_managers.hpp"

#include "diag/esp32c3/usb_serial_jtag_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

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
    static time::TimeManager timeManager;
    return timeManager;
}

diag::DiagManager &checkDiag(time::Clocks clocks)
{
    static diag::UsbSerialJtagLogSink logSink;
    static diag::DiagManager diagManager{clocks, checkTime(), logSink};
    return diagManager;
}

CheckManagersResult startCheckManagers(time::Clocks clocks)
{
    if (!started.has_value())
    {
        const bool running = checkTime().init() && checkDiag(clocks).init();
        started = running ? CheckManagersResult::OK : CheckManagersResult::NOT_STARTED;
    }
    return *started;
}

} // namespace quadrille::datalink
