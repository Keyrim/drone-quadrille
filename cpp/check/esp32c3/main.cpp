// The board check of the Wi-Fi module: runs the check of every library on the real chip, one
// after the other, and prints each result next to the value expected, on the USB serial port.
// The check of time runs first, on the timer manager of the program, which app_main() starts
// before it. Then the checks of datalink run by the path of the speed test, set in
// speed_test_settings.hpp: on UART, the check in memory, then the speed test of the UART link,
// against the flight controller board running its test program; on WIFI, the Wi-Fi joined, the
// speed test over UDP, against the ground running ground-speed-check; on CHAIN, the Wi-Fi joined,
// the relay between the two. A speed test whose peers never come prints so, and fails. Last, the
// call of a timer reads the least stack the thread of the timers has left free.

#include "check_managers.hpp"
#include "datalink_check.hpp"
#include "speed_test_settings.hpp"
#include "time_check.hpp"
#include "wifi_check.hpp"

#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_os/notification.hpp>
#include <act_os/thread.hpp>
#include <act_timer/timer.hpp>
#include <act_timer/timer_manager.hpp>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string_view>

namespace
{

using quadrille::datalink::SPEED_TEST_PATH;
using quadrille::datalink::SpeedTestPath;

/** @brief The priority of the thread of the timers: above the tasks its calls post to */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 3072;

/** @brief The longest wait for the call of a timer that reads the stack of the thread of the
 *         timers */
constexpr act::os::Clock::duration TIMERS_CALL_WAIT = std::chrono::seconds{1};

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the objects of the program,
// static as on the board.
act::timer::TimerManager timers;
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/**
 * @brief Run the checks of datalink of the path of the speed test, each whatever the result of
 *        the one before, but a test over the Wi-Fi, which needs it joined. Only the objects of the
 *        path are linked: a check of another path is not called
 * @return true if every check run passed
 */
bool runPathChecks()
{
    // The timers of the program: the one manager of the module, given for both clocks.
    const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
    if constexpr (SPEED_TEST_PATH == SpeedTestPath::UART)
    {
        const bool datalinkPassed = quadrille::datalink::runBoardCheck(clocks);
        const bool speedPassed = quadrille::datalink::runUartSpeedTest(clocks);
        return datalinkPassed && speedPassed;
    }
    else
    {
        // Its 100 KB of static memory would leave the Wi-Fi too little heap.
        std::printf("datalink: the check in memory runs on the path UART only: left out\n");
        if (quadrille::datalink::startCheckManagers(clocks) !=
            quadrille::datalink::CheckManagersResult::OK)
        {
            std::printf("board check: the time or the logs of the checks did not start  FAILED\n");
            return false;
        }
        // The Wi-Fi first: it starts lwIP, which EspUdpLink needs.
        if (!quadrille::wifi::startCheckWifi(clocks, quadrille::datalink::checkDiag(clocks)))
        {
            std::printf("board check: no Wi-Fi, the test of the path does not run  FAILED\n");
            return false;
        }
        if constexpr (SPEED_TEST_PATH == SpeedTestPath::WIFI)
        {
            return quadrille::datalink::runUdpSpeedTest(clocks);
        }
        else
        {
            return quadrille::datalink::runRelay(clocks);
        }
    }
}

/** @brief What the call of a timer reads in the thread of the timers */
struct TimersStackRead
{
    act::os::Notification called;            ///< Notified once the stack is read
    std::atomic<std::uint32_t> leftBytes{0}; ///< The least stack the thread left free, in bytes
};

/**
 * @brief Print the least stack the thread of the timers has left free, in bytes, read in that
 *        thread by the call of a timer
 * @return true if the call came within TIMERS_CALL_WAIT
 */
bool printTimersStackLeft()
{
    // Before the timer, which is destroyed first and waits for its call in progress.
    TimersStackRead read;
    act::timer::Timer timer{timers, [&read](act::timer::Timer::StartId /*start*/) {
                                read.leftBytes = uxTaskGetStackHighWaterMark(nullptr);
                                read.called.notify();
                            }};
    timer.startOnce(act::timer::Timer::MIN_DELAY);
    const bool called = read.called.waitUntil(act::os::Clock::now() + TIMERS_CALL_WAIT);
    if (called)
    {
        std::printf("board check: timersStackLeftBytes %" PRIu32 "\n", read.leftBytes.load());
    }
    else
    {
        std::printf("board check: the call of a timer did not come  FAILED\n");
    }
    return called;
}

} // namespace

extern "C" void app_main()
{
    const std::string_view path = quadrille::datalink::speedTestPathName(SPEED_TEST_PATH);
    std::printf("board check: start, path %.*s\n", static_cast<int>(path.size()), path.data());
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    // Each check runs, whatever the result of the one before.
    const bool timePassed = quadrille::time::runBoardCheck(timers);
    const bool pathPassed = runPathChecks();
    // Once the checks ran: what they took of the stack of the timers is in the figure.
    const bool timersRead = printTimersStackLeft();
    std::printf("board check: %s\n", timePassed && pathPassed && timersRead ? "PASSED" : "FAILED");
}
