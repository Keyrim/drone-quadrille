// The speed test on the flight controller board: LinkSpeedTest over Usart1Link, in an active
// object, against the other end of the path of speed_test_settings.hpp, the gateway of the Wi-Fi
// module on UART, the ground behind it on CHAIN, its identity and its start number drawn from the
// RNG of the STM32.

#include "uart_speed_check.hpp"

#include "link_speed_test.hpp"
#include "speed_test_settings.hpp"
#include "stack_probe.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/stm32f405/hardware_identity.hpp"
#include "datalink/stm32f405/usart1_link.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"
#include "uart/stm32f405/usart_id.hpp"
#include "uart/stm32f405/usart_port.hpp"
#include "worker/stm32f405/freertos_worker.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <act_ao/active_object.hpp>
#include <act_os/thread.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

namespace quadrille::datalink
{
namespace
{

    /** @brief The pause after each line logged, in milliseconds: RTT drops a line it cannot hold */
    constexpr std::uint32_t LINE_PAUSE_MS = 10;

    /** @brief The priority of the object of datalink, as in the program of the board */
    constexpr UBaseType_t DATALINK_PRIORITY = configMAX_PRIORITIES - 3U;

    /** @brief The size of the stack of the object of datalink, in bytes, as in the program of the
     *         board */
    constexpr std::size_t DATALINK_STACK_BYTES = 4096;

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the objects of the test,
    // static, never destroyed: the peer may wait for the acknowledgements of its last records once
    // the test is over. The link and the object are made before the scheduler starts, the object
    // before the test, whose manager posts to it.
    std::array<std::uint8_t, Usart1Link::RECEIVE_RING_SIZE> receiveRing{};
    std::array<std::uint8_t, Usart1Link::SEND_RING_SIZE> sendRing{};
    uart::UsartPort port{uart::UsartId::USART_1, SPEED_TEST_BAUD, receiveRing, sendRing};
    std::array<StackType_t, Usart1Link::STACK_DEPTH> receiveStack{};
    worker::FreeRtosWorker receiveWorker{"usart1", Usart1Link::TASK_PRIORITY, receiveStack};
    Usart1Link link{port, receiveWorker};
    act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY> thread;
    act::os::ThreadStack<DATALINK_STACK_BYTES> threadStack;
    /** @brief Made by runUartSpeedTest(), once the identity is drawn; a UART never runs a window
     *         larger than the default, so it holds no more */
    std::optional<BasicLinkSpeedTest<MAX_IN_FLIGHT_PER_NEIGHBOUR>> speedTest;
    /** @brief Made by runUartSpeedTest(), once datalink started */
    std::optional<StackProbe> stackProbe;
    // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

    /**
     * @brief Draw the identity of the node, two words, and its start number, one, from the RNG
     * @param identity Where the identity and the start number are written
     * @return OK, or NO_WORD when the RNG gave no word
     */
    [[nodiscard]] DrawResult drawIdentity(NodeIdentity &identity)
    {
        std::uint32_t high = 0;
        std::uint32_t low = 0;
        std::uint32_t start = 0;
        for (std::uint32_t *word : {&high, &low, &start})
        {
            if (drawRandomWord(*word) != DrawResult::OK)
            {
                return DrawResult::NO_WORD;
            }
        }
        identity.id = (NodeId{high} << std::numeric_limits<std::uint32_t>::digits) | low;
        identity.start = start;
        return DrawResult::OK;
    }

    /** @brief Blocks the calling task for the time asked, and for one tick at least, so that the
     *         tasks below it run */
    void sleepMs(std::uint32_t milliseconds)
    {
        vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(milliseconds)));
    }

    /** @brief The stack the calling task left free at the least, in words */
    std::uint32_t freeStackWords()
    {
        return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
    }

    /** @brief Log a number of the test, then pause LINE_PAUSE_MS */
    void logValue(const diag::Logger &logger, const char *name, std::uint32_t value)
    {
        logger.info() << "speed test: " << name << ' ' << value;
        sleepMs(LINE_PAUSE_MS);
    }

} // namespace

bool runUartSpeedTest(time::Clocks clocks, time::TimeManager &time, diag::DiagManager &diag)
{
    const diag::Logger &logger = diag.rootLogger();
    const std::optional<NodeType> peer =
        speedTestPeer(NodeType::FLIGHT_CONTROLLER, SPEED_TEST_PATH);
    if (!peer.has_value())
    {
        logger.info() << "speed test: the flight controller board is not on the path "
                      << speedTestPathName(SPEED_TEST_PATH) << ", nothing to test: skipped";
        sleepMs(LINE_PAUSE_MS);
        return true;
    }
    NodeIdentity self{.id = 0, .type = NodeType::FLIGHT_CONTROLLER, .start = 0};
    if (drawIdentity(self) != DrawResult::OK)
    {
        logger.error() << "speed test: the RNG gave no number";
        return false;
    }
    const LinkSpeedTestOptions options{
        .self = self,
        .peer = *peer,
        .sends = speedTestSends(NodeType::FLIGHT_CONTROLLER),
        .peerSends = speedTestSends(*peer),
        .path = SPEED_TEST_PATH,
        .timing = UART_TIMING,
        // The UART of the board is on the path, its narrowest hop.
        .baud = SPEED_TEST_BAUD,
        .peerWaitMs = 0, // for ever: the peer may start long after the board
        .window = MAX_IN_FLIGHT_PER_NEIGHBOUR,
        .datagramSize = 0, // a UART
    };
    BasicLinkSpeedTest<MAX_IN_FLIGHT_PER_NEIGHBOUR> &test =
        speedTest.emplace(clocks, time, diag, thread, link, options);
    if (test.start())
    {
        stackProbe.emplace(test.manager(), &freeStackWords);
        thread.start(test.manager(),
                     {.name = "datalink", .priority = DATALINK_PRIORITY, .stack = threadStack});
    }
    // All false and zero when datalink did not start.
    const LinkSpeedTestResult result = test.run(&sleepMs);

    logValue(logger,
             "datalinkStackLeftWords",
             stackProbe.has_value() ? stackProbe->leastFree() : 0U);
    logValue(logger, "receiveStackLeftWords", receiveWorker.minimumFreeStackWords());
    logValue(logger,
             "testStackLeftWords",
             static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr)));
    logger.info() << "speed test: " << (result.passed ? "ok" : "FAILED");
    sleepMs(LINE_PAUSE_MS);
    return result.passed;
}

} // namespace quadrille::datalink
