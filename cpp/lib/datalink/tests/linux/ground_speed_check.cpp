// The speed test of the ground on the laptop: LinkSpeedTest over UdpLink, in an active object,
// against the Wi-Fi module or the flight controller board, as SPEED_TEST_PATH says, under a time,
// timers and a diag of its own, its logs on the standard output.

#include "ground_speed_check.hpp"

#include "link_speed_test.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_timer/timer_manager.hpp>

#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <system_error>
#include <thread>

namespace quadrille::datalink
{
namespace
{

    /** @brief The longest wait for the peer, in milliseconds: the program must end */
    constexpr std::uint32_t PEER_WAIT_MS = 60'000;

    /** @brief Blocks the calling thread for the time asked */
    void sleepMs(std::uint32_t milliseconds)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
    }

} // namespace

bool runGroundSpeedTest(std::uint16_t discoveryPort)
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). Both clocks are real time. The timers first: a thread that does not start is the
    // one exception of the laptop (CPP-5).
    act::timer::TimerManager timers;
    try
    {
        timers.start({.name = "timers"});
    }
    catch (const std::system_error &)
    {
        std::cerr << "ground-speed-check: the thread of the timers did not start  FAILED\n";
        return false;
    }
    time::SteadyClockDriver systemClockDriver;
    time::SteadyClockDriver logicalClockDriver;
    time::TimeManager time{systemClockDriver, logicalClockDriver};
    if (!time.init())
    {
        // No logs yet: they read the time.
        std::cerr << "ground-speed-check: the time did not start  FAILED\n";
        return false;
    }
    time.setDisplayOffset(systemClockDriver.displayOffsetFromOs());

    diag::StdoutLogSink console;
    diag::DiagManager diag{time, console};
    if (!diag.init())
    {
        std::cerr << "ground-speed-check: the logs did not start  FAILED\n";
        return false;
    }
    const diag::Logger &logger = diag.rootLogger();

    const std::optional<NodeType> peer = speedTestPeer(NodeType::BACKEND, SPEED_TEST_PATH);
    if (!peer.has_value())
    {
        logger.info() << "ground-speed-check: the ground is not on the path "
                      << speedTestPathName(SPEED_TEST_PATH) << ", nothing to test: skipped";
        return true;
    }

    // Before the test, whose manager posts to it.
    act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY> thread;
    UdpLink link{diag, discoveryPort, SPEED_TEST_DATAGRAM_SIZE};
    const LinkSpeedTestOptions options{
        .self = {.id = drawRandomNumber(),
                 .type = NodeType::BACKEND,
                 .start = static_cast<std::uint32_t>(drawRandomNumber())},
        .peer = *peer,
        .sends = speedTestSends(NodeType::BACKEND),
        .peerSends = speedTestSends(*peer),
        .path = SPEED_TEST_PATH,
        .timing = UDP_TIMING,
        // The UART of CHAIN is its narrowest hop; WIFI has none.
        .baud = SPEED_TEST_PATH == SpeedTestPath::CHAIN ? SPEED_TEST_BAUD : 0,
        .peerWaitMs = PEER_WAIT_MS,
        // The relay of CHAIN is sized for the default window on both its links.
        .window = SPEED_TEST_PATH == SpeedTestPath::WIFI ? SPEED_TEST_UDP_WINDOW
                                                         : MAX_IN_FLIGHT_PER_NEIGHBOUR,
        .datagramSize = SPEED_TEST_DATAGRAM_SIZE,
    };
    // On the heap: the memory of a node is large for a stack.
    const auto test =
        std::make_unique<LinkSpeedTest>(time::Clocks{.system = timers, .logical = timers},
                                        time,
                                        diag,
                                        thread,
                                        link,
                                        options);
    if (!test->start())
    {
        logger.info() << "ground-speed-check: FAILED";
        return false;
    }
    try
    {
        thread.start(test->manager(), {.name = "datalink"});
    }
    catch (const std::system_error &)
    {
        test->stop();
        logger.error() << "ground-speed-check: the thread of datalink did not start  FAILED";
        return false;
    }
    const LinkSpeedTestResult result = test->run(&sleepMs);
    // The peer may wait for the acknowledgements of its last records, which a record sent again
    // brings again.
    sleepMs(LinkSpeedTest::IDLE_END_MS);
    test->stop();
    thread.stop();

    logger.info() << "ground-speed-check: " << (result.passed ? "PASSED" : "FAILED");
    return result.passed;
}

} // namespace quadrille::datalink
