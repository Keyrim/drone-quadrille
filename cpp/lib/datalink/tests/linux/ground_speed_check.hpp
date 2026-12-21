#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief Run the speed test of the ground, at an end of SPEED_TEST_PATH: a node of datalink of
 *        type BACKEND over a UdpLink on the port of the discovery, timed by UDP_TIMING, in an
 *        active object, its identity and its start number drawn by drawRandomNumber(),
 *        against the Wi-Fi module on WIFI, the flight controller board on CHAIN
 *        (link_speed_test.hpp); its logs on the standard output, its report, then its verdict
 * @param discoveryPort The UDP port of the discovery, that every node of the network binds and
 *                      broadcasts to
 * @return true if the peer appeared within 60 s and nothing was lost nor taken twice, or the
 *         ground is not on the path, UART, which it logs as skipped; false too when the timers,
 *         the time or the logs did not start, written to the standard error, or datalink or its
 *         thread did not start
 * @note Blocks until the test ends, about 3 min at the most, then keeps the node running for
 *       LinkSpeedTest::IDLE_END_MS, so that the peer gets the acknowledgements of its last
 *       records, and stops it. Called once.
 */
bool runGroundSpeedTest(std::uint16_t discoveryPort);

} // namespace quadrille::datalink
