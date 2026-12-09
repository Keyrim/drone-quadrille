#pragma once

namespace quadrille::datalink
{

/**
 * @brief Check datalink on the Wi-Fi module: three managers, drone - gateway - ground, over
 *        links in memory, each in its own EspDatalinkDriver, under the time and the diag of the
 *        checks, on the real chip (board_scenario.hpp); prints each result next to the value
 *        expected
 * @return true if every result is the one expected
 * @note Blocks for about 10 s; called once, from app_main(): the scenario it runs keeps its nodes
 *       in static memory, and runs once only.
 */
bool runBoardCheck();

/**
 * @brief Run the speed test of the UART link on the Wi-Fi module: a node of datalink, a gateway,
 *        over EspUartLink at SPEED_TEST_BAUD, against the flight controller board
 *        (link_speed_test.hpp), under the time and the diag of the checks, its identity and its
 *        start number drawn by esp_random(); the test logs its report, then this prints the least
 *        stack left free by the task of datalink, the receive task of the link and the task of
 *        the test, then its verdict
 * @return true if the board appeared within 60 s and nothing was lost nor taken twice
 * @note Blocks until the test ends, about 3 min at the most; called once, from app_main(). The
 *       link and the task of datalink keep running once it returns: the peer may wait for the
 *       acknowledgements of its last records.
 */
bool runUartSpeedTest();

} // namespace quadrille::datalink
