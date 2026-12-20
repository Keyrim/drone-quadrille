#pragma once

#include "speed_test_settings.hpp"

#include "datalink/models/link_timing.hpp"
#include "time/types/clocks.hpp"

#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

class AbsLink;

/**
 * @brief Run the speed test of a path on the Wi-Fi module, at an end of it: a node of datalink, a
 *        gateway, over the link given, in an active object of its own, against the other end of
 *        the path (link_speed_test.hpp), in the task of the checks of a link
 *        (link_check_task.hpp), under the timers given and the time and the diag of the checks,
 *        its identity and its start number drawn by esp_random(); prints the heap free before the
 *        test starts its link, the test logs its report, then this prints the least stack left
 *        free by the object of datalink, the receive task of the link and the task of the test,
 *        and the least heap ever free, then its verdict
 * @param clocks The timers of the program, for both clocks of datalink, started
 * @param link The link of the path, not started; must outlive the program
 * @param receiveStackLeftBytes Reads the least stack the receive task of the link left free, in
 *                              bytes
 * @param path The path, of which the module is an end: UART or WIFI
 * @param timing The times of the link layer of the link: UART_TIMING or UDP_TIMING
 * @param baud The baud rate of the UART on the path, for the theoretical throughput; 0 when none
 *             is
 * @param window The most DATA in flight to the peer, 1 to the larger of SPEED_TEST_UDP_WINDOW and
 *               MAX_IN_FLIGHT_PER_NEIGHBOUR: the window the link is given
 * @param datagramSize The most bytes of a datagram of the link, written in the report; 0 when the
 *                     link is not made of datagrams
 * @return true if the peer appeared within LINK_CHECK_PEER_WAIT_MS and nothing was lost nor taken
 *         twice; false too when the module is not an end of the path
 * @note Blocks until the test ends, about 3 min at the most; called once, from app_main(). The
 *       object and the test are static, made at the call, so that a program that runs another
 *       check of a link does not hold them. The link and the object of datalink keep running once
 *       it returns: the peer may wait for the acknowledgements of its last records.
 */
[[nodiscard]] bool runModuleSpeedTest(time::Clocks clocks,
                                      AbsLink &link,
                                      std::uint32_t (*receiveStackLeftBytes)(),
                                      SpeedTestPath path,
                                      const LinkTiming &timing,
                                      std::uint32_t baud,
                                      std::size_t window,
                                      std::size_t datagramSize);

} // namespace quadrille::datalink
