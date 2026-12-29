// gateway: carries the drone data between the flight controller board and the Wi-Fi network. Its
// logs go to the USB serial port, and to the backend by the reliable delivery.

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/esp32c3/esp_uart_link.hpp"
#include "datalink/esp32c3/esp_udp_link.hpp"
#include "datalink/esp32c3/hardware_identity.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/esp32c3/usb_serial_jtag_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_sink.hpp"
#include "diag/services/logger.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"
#include "wifi/esp32c3/esp_wifi_driver.hpp"
#include "wifi/models/wifi_config.hpp"
#include "wifi/models/wifi_status.hpp"
#include "wifi/services/wifi_manager.hpp"
#include "wifi/types/wifi_state.hpp"
#include "wifi/wifi_values.hpp"

#include <act_ao/active_object.hpp>
#include <act_os/thread.hpp>
#include <act_timer/timer_manager.hpp>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>

#include <array>
#include <cstddef>

namespace
{

/** @brief The priority of the thread of the timers: above the tasks its calls post to */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 3U;
/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 3072;

/** @brief The priority of the object of datalink: below the receive task of the UART link, which
 *         must never be late behind its work, and below the thread of the timers */
constexpr UBaseType_t DATALINK_PRIORITY = configMAX_PRIORITIES - 5U;

/** @brief The size of the stack of the object of datalink, in bytes, as the task of datalink had
 *         before it */
constexpr std::size_t DATALINK_STACK_BYTES = 3584;

/** @brief The nodes the table holds: the backend, the flight controller board, and room to
 *         spare */
constexpr std::size_t NODES = 16;
/** @brief The neighbours each link layer knows at once: the board on the UART; over UDP, the
 *         backend and the other nodes of the network */
constexpr std::size_t NEIGHBOURS = 4;
/** @brief The DATA in flight on each link layer, its neighbours together: two windows */
constexpr std::size_t IN_FLIGHT = 2 * quadrille::datalink::MAX_IN_FLIGHT_PER_NEIGHBOUR;
/** @brief The blocks queued for the thread, as the relay of CHAIN: on each link, a window of DATA
 *         of its other end, and the ACK of a window of its own */
constexpr std::size_t RECEIVED = 4 * quadrille::datalink::MAX_IN_FLIGHT_PER_NEIGHBOUR;
/** @brief The lines kept while the backend is not heard, or has not acknowledged them */
constexpr std::size_t KEPT_LINES = 64;

/** @brief The blocks of the bulk lane held until the backend acknowledges them: 58 KB, 55 ms at a
 *         megabyte a second, for the pauses of the Wi-Fi */
constexpr std::size_t RELAYED_BLOCKS = 40;
/** @brief The nodes whose blocks are relayed at once: the flight controller board, and the one it
 *         was before, when another is plugged */
constexpr std::size_t RELAYED_ORIGINS = 2;

// The program lives as long as the module runs: its objects are static. app_main() makes the
// others in their turn.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
act::timer::TimerManager timers;
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
/** @brief The one manager of the module, given for both clocks: both are real time */
const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
quadrille::time::TimeManager timeManager;
quadrille::diag::UsbSerialJtagLogSink logSink;
quadrille::diag::DiagManager diagManager{clocks, logSink};
act::os::ThreadStack<DATALINK_STACK_BYTES> datalinkStack;
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

} // namespace

extern "C" void app_main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). Each object is static, made in its turn, never on the small stack of app_main().
    // On a failure, app_main() returns, and what started runs on.
    // The timers first: the logs read them.
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    if (!timeManager.init() || !diagManager.init())
    {
        return;
    }
    const quadrille::diag::Logger &logger = diagManager.rootLogger();

    // The Wi-Fi first: its driver starts lwIP, which EspUdpLink needs. It joins in the background:
    // nothing here waits for the network.
    static quadrille::wifi::EspWifiDriver wifiDriver{diagManager};
    static quadrille::wifi::WifiManager wifiManager{
        clocks,
        diagManager,
        wifiDriver,
        quadrille::wifi::WifiConfig{.ssid = quadrille::wifi::WIFI_SSID,
                                    .password = quadrille::wifi::WIFI_PASSWORD}};
    if (!wifiManager.init())
    {
        logger.error()
            << "the Wi-Fi did not start: nothing relayed, the lines stay on the USB port";
        return;
    }
    // EspUdpLink needs lwIP, which only the driver of the Wi-Fi starts: not with an empty SSID.
    if (wifiManager.status().state == quadrille::wifi::WifiState::OFF)
    {
        logger.error() << "no Wi-Fi network is configured: nothing relayed, the lines stay on the "
                          "USB port";
        return;
    }

    // Once the Wi-Fi is started: esp_random() is then truly random.
    quadrille::datalink::NodeIdentity self{};
    if (quadrille::datalink::readHardwareIdentity(quadrille::datalink::NodeType::GATEWAY, self) !=
        quadrille::datalink::ReadIdentityResult::OK)
    {
        logger.error() << "no identity, the MAC address was not read: nothing relayed, the lines "
                          "stay on the USB port";
        return;
    }

    // datalink over two links, each with the default window of LinkConfig: the UART towards the
    // flight controller board, and UDP, on the port of the discovery, towards the ground. Its
    // object is made before it, which posts to it, and started once it started.
    static quadrille::datalink::EspUartLink uartLink{QUADRILLE_DATALINK_UART_BAUD};
    static quadrille::datalink::EspUdpLink udpLink{diagManager, QUADRILLE_DATALINK_PORT};
    static act::ao::ActiveObject<quadrille::datalink::DatalinkWakeUp,
                                 quadrille::datalink::DatalinkManager::QUEUE_CAPACITY>
        datalinkThread;
    static quadrille::datalink::DatalinkBuffers<2, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
    const std::array<quadrille::datalink::LinkConfig, 2> links{{
        {.link = &uartLink, .timing = quadrille::datalink::UART_TIMING},
        {.link = &udpLink, .timing = quadrille::datalink::UDP_TIMING},
    }};
    static quadrille::datalink::DatalinkManager
        datalink{clocks, timeManager, diagManager, datalinkThread, links, self, buffers.storage()};
    if (!datalink.init())
    {
        logger.error() << "datalink did not start: nothing relayed, the lines stay on the USB port";
        return;
    }
    datalinkThread.start(
        datalink,
        {.name = "datalink", .priority = DATALINK_PRIORITY, .stack = datalinkStack});

    // The bulk lane, which relays the samples of telemetry, over the same links in the same order.
    static const std::array<quadrille::datalink::AbsBulkLink *, 2> bulkLinks{&uartLink, &udpLink};
    static quadrille::datalink::BulkBuffers<RELAYED_BLOCKS, RELAYED_ORIGINS> relayedBlocks;
    static const quadrille::datalink::BulkLane bulkLane{datalink,
                                                        bulkLinks,
                                                        relayedBlocks.storage(),
                                                        quadrille::datalink::BULK_UDP_RETRY};

    // The lines go to the backend too, kept until it acknowledges them. Without the sink,
    // datalink runs on: it relays the drone data.
    static quadrille::datalink::ReliableSenderBuffers<1, KEPT_LINES> lines;
    static quadrille::diag::GroundLogSink groundSink{clocks, datalink, lines.storage()};
    if (diagManager.addSink(groundSink) != quadrille::diag::DiagManager::AddSinkResult::OK)
    {
        logger.error() << "the sink of the ground is not added: the lines stay on the USB port";
        return;
    }
    logger.info() << "gateway started, identity " << quadrille::datalink::NodeIdText{self.id}.text()
                  << ", heap free " << esp_get_free_heap_size();
}
