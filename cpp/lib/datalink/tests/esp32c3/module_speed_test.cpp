// The speed test of a path on the Wi-Fi module, at an end of it: LinkSpeedTest over the link of the
// path, in an active object, in the task of the checks of a link, under the timers of the program
// and the time and the diag of the checks (check_managers.hpp).

#include "module_speed_test.hpp"

#include "check_managers.hpp"
#include "link_check_task.hpp"
#include "link_speed_test.hpp"
#include "stack_probe.hpp"

#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_os/thread.hpp>
#include <esp_system.h>

#include <cstddef>
#include <cstdio>
#include <optional>

namespace quadrille::datalink
{

bool runModuleSpeedTest(time::Clocks clocks,
                        AbsLink &link,
                        std::uint32_t (*receiveStackLeftBytes)(),
                        SpeedTestPath path,
                        const LinkTiming &timing,
                        std::uint32_t baud,
                        std::size_t window,
                        std::size_t datagramSize)
{
    if (startCheckManagers(clocks) != CheckManagersResult::OK)
    {
        std::printf("speed test: init FAILED\n");
        return false;
    }
    const std::optional<NodeType> peer = speedTestPeer(NodeType::GATEWAY, path);
    if (!peer.has_value())
    {
        std::printf("speed test: the module relays on this path, it is not an end  FAILED\n");
        return false;
    }

    // The objects of the test, static, never destroyed: the peer may wait for the acknowledgements
    // of its last records once the test is over. The object first, which the manager posts to.
    static act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY> thread;
    static act::os::ThreadStack<LINK_CHECK_DATALINK_STACK_BYTES> threadStack;
    static LinkSpeedTest speedTest{clocks,
                                   checkTime(),
                                   checkDiag(clocks),
                                   thread,
                                   link,
                                   LinkSpeedTestOptions{
                                       .self = drawLinkCheckIdentity(NodeType::GATEWAY),
                                       .peer = *peer,
                                       .sends = speedTestSends(NodeType::GATEWAY),
                                       .peerSends = speedTestSends(*peer),
                                       .path = path,
                                       .timing = timing,
                                       .baud = baud,
                                       .peerWaitMs = LINK_CHECK_PEER_WAIT_MS,
                                       .window = window,
                                       .datagramSize = datagramSize,
                                   }};
    /** @brief Made by the task of the test, once datalink started */
    static std::optional<StackProbe> probe;
    /** @brief Written by the task of the test before it ends */
    static LinkSpeedTestResult result{};

    printLinkCheckValue("speed test", "heapFreeBytes", esp_get_free_heap_size());
    std::uint32_t testStackLeft = 0;
    if (runLinkCheckTask(
            "speed test",
            [] {
                if (speedTest.start())
                {
                    probe.emplace(speedTest.manager(), &linkCheckStackLeftBytes);
                    thread.start(speedTest.manager(),
                                 {.name = "datalink",
                                  .priority = LINK_CHECK_DATALINK_PRIORITY,
                                  .stack = threadStack});
                }
                // All false and zero when datalink did not start.
                result = speedTest.run(&sleepInLinkCheck);
            },
            testStackLeft) != LinkCheckTaskResult::OK)
    {
        return false;
    }

    printLinkCheckValue("speed test",
                        "datalinkStackLeftBytes",
                        probe.has_value() ? probe->leastFree() : 0U);
    printLinkCheckValue("speed test", "receiveStackLeftBytes", receiveStackLeftBytes());
    printLinkCheckValue("speed test", "testStackLeftBytes", testStackLeft);
    printLinkCheckValue("speed test", "heapLeastFreeBytes", esp_get_minimum_free_heap_size());
    std::printf("speed test: %s\n", result.passed ? "ok" : "FAILED");
    return result.passed;
}

} // namespace quadrille::datalink
