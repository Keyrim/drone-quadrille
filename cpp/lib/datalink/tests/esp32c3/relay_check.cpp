// The relay of the path CHAIN on the Wi-Fi module: LinkRelayNode over EspUartLink, towards the
// flight controller board, and EspUdpLink, on the port of the discovery, towards the ground, in an
// active object, in the task of the checks of a link (link_check_task.hpp), under the timers of
// the program and the time and the diag of the checks (check_managers.hpp).

#include "check_managers.hpp"
#include "datalink_check.hpp"
#include "link_check_task.hpp"
#include "link_relay_node.hpp"
#include "speed_test_settings.hpp"
#include "stack_probe.hpp"

#include "datalink/constants/link_timings.hpp"
#include "datalink/esp32c3/esp_uart_link.hpp"
#include "datalink/esp32c3/esp_udp_link.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_type.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_os/thread.hpp>
#include <esp_system.h>

#include <array>
#include <cstdint>
#include <cstdio>
#include <optional>

namespace quadrille::datalink
{

bool runRelay(time::Clocks clocks)
{
    if (startCheckManagers(clocks) != CheckManagersResult::OK)
    {
        std::printf("relay: init FAILED\n");
        return false;
    }

    // The objects of the relay, static, never destroyed: the ends may wait for the
    // acknowledgements of their last records once the relay is over. Made at the call, so that a
    // program that runs another check of a link does not hold them. The object before the relay,
    // whose manager posts to it.
    static EspUartLink uartLink{SPEED_TEST_BAUD};
    static EspUdpLink udpLink{checkDiag(clocks), QUADRILLE_DATALINK_PORT, SPEED_TEST_DATAGRAM_SIZE};
    static act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY> thread;
    static act::os::ThreadStack<LINK_CHECK_DATALINK_STACK_BYTES> threadStack;
    static LinkRelayNode relay{clocks,
                               checkTime(),
                               checkDiag(clocks),
                               thread,
                               std::array<LinkConfig, 2>{{
                                   {.link = &uartLink, .timing = UART_TIMING},
                                   {.link = &udpLink, .timing = UDP_TIMING},
                               }},
                               drawLinkCheckIdentity(NodeType::GATEWAY),
                               LINK_CHECK_PEER_WAIT_MS};
    /** @brief Made by the task of the relay, once datalink started */
    static std::optional<StackProbe> probe;
    /** @brief Written by the task of the relay before it ends */
    static LinkRelayResult result{};

    std::printf("relay: link 0 is the UART, towards the flight controller board, link 1 the UDP, "
                "towards the ground\n");
    printLinkCheckValue("relay", "heapFreeBytes", esp_get_free_heap_size());
    std::uint32_t relayStackLeft = 0;
    if (runLinkCheckTask(
            "relay",
            [] {
                if (relay.start())
                {
                    probe.emplace(relay.manager(), &linkCheckStackLeftBytes);
                    thread.start(relay.manager(),
                                 {.name = "datalink",
                                  .priority = LINK_CHECK_DATALINK_PRIORITY,
                                  .stack = threadStack});
                }
                // All false and zero when datalink did not start.
                result = relay.run(&sleepInLinkCheck);
            },
            relayStackLeft) != LinkCheckTaskResult::OK)
    {
        return false;
    }

    printLinkCheckValue("relay",
                        "datalinkStackLeftBytes",
                        probe.has_value() ? probe->leastFree() : 0U);
    printLinkCheckValue("relay", "uartReceiveStackLeftBytes", uartLink.minimumFreeStackBytes());
    printLinkCheckValue("relay", "udpReceiveStackLeftBytes", udpLink.minimumFreeStackBytes());
    printLinkCheckValue("relay", "relayStackLeftBytes", relayStackLeft);
    printLinkCheckValue("relay", "heapLeastFreeBytes", esp_get_minimum_free_heap_size());
    // The relay grades nothing else: the ends do.
    std::printf("relay: %s\n", result.endsMet ? "ok" : "FAILED");
    return result.endsMet;
}

} // namespace quadrille::datalink
