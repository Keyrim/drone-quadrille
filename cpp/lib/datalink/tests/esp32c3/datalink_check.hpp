#pragma once

#include "time/types/clocks.hpp"

namespace quadrille::datalink
{

/**
 * @brief Check datalink on the Wi-Fi module: three managers, drone - gateway - ground, over
 *        links in memory, each in its own active object, under the timers given and the time and
 *        the diag of the checks, on the real chip (board_scenario.hpp); prints each result next
 *        to the value expected
 * @param clocks The timers of the program, for both clocks of datalink, started
 * @return true if every result is the one expected
 * @note Blocks for about 10 s; called once, from app_main(): the scenario it runs keeps its nodes
 *       in static memory, about 100 KB, and runs once only.
 */
bool runBoardCheck(time::Clocks clocks);

/**
 * @brief Run the speed test of the path UART on the Wi-Fi module: a node of datalink, a gateway,
 *        over EspUartLink at SPEED_TEST_BAUD, timed by UART_TIMING, against the flight controller
 *        board (module_speed_test.hpp); prints the heap, the test logs its report, then this
 *        prints the stacks and its verdict
 * @param clocks The timers of the program, for both clocks of datalink, started
 * @return true if the board appeared within 60 s and nothing was lost nor taken twice
 * @note Blocks until the test ends, about 3 min at the most; called once, from app_main(). The
 *       link and the object of datalink keep running once it returns: the peer may wait for the
 *       acknowledgements of its last records.
 */
bool runUartSpeedTest(time::Clocks clocks);

/**
 * @brief Run the speed test of the path WIFI on the Wi-Fi module: a node of datalink, a gateway,
 *        over EspUdpLink on the port of the discovery, QUADRILLE_DATALINK_PORT, timed by
 *        UDP_TIMING, against the ground (module_speed_test.hpp); prints the heap, the test logs
 *        its report, then this prints the stacks and its verdict
 * @param clocks The timers of the program, for both clocks of datalink, started
 * @return true if the ground appeared within 60 s and nothing was lost nor taken twice
 * @note Blocks until the test ends, about 3 min at the most; called once, from app_main(), once
 *       the Wi-Fi is started, which starts lwIP: EspUdpLink needs it. The link and the object of
 *       datalink keep running once it returns: the peer may wait for the acknowledgements of its
 *       last records.
 */
bool runUdpSpeedTest(time::Clocks clocks);

/**
 * @brief Run the relay of the path CHAIN on the Wi-Fi module: a node of datalink, a gateway, over
 *        EspUartLink at SPEED_TEST_BAUD, timed by UART_TIMING, towards the flight controller
 *        board, and EspUdpLink on the port of the discovery, QUADRILLE_DATALINK_PORT, timed by
 *        UDP_TIMING, towards the ground (link_relay_node.hpp), in the task of the checks of a link
 *        (link_check_task.hpp), under the timers given and the time and the diag of the checks,
 *        its identity and its start number drawn by esp_random(); prints which link is which and
 *        the heap free before it starts its links, the relay logs its report, then this prints the
 *        least stack left free by the object of datalink, the receive task of each link and the
 *        task of the relay, and the least heap ever free, then its verdict
 * @param clocks The timers of the program, for both clocks of datalink, started
 * @return true if the flight controller board and the ground both appeared within 60 s: the
 *         relay grades nothing else, the ends do
 * @note Blocks until the relay ends, about 3 min at the most; called once, from app_main(), once
 *       the Wi-Fi is started, which starts lwIP: EspUdpLink needs it. The links and the object of
 *       datalink keep running once it returns: the ends may wait for the acknowledgements of their
 *       last records.
 */
bool runRelay(time::Clocks clocks);

} // namespace quadrille::datalink
