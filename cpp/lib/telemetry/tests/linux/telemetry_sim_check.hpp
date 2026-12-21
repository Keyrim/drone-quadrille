#pragma once

#include <cstdint>

namespace quadrille::telemetry
{

/** @brief What runTelemetrySimCheck() did */
enum class SimCheckResult : std::uint8_t
{
    OK,         ///< Ran until a signal, then stopped
    NOT_STARTED ///< The time, the logs, datalink or telemetry did not start: logged, or written to
                ///< the standard error before the logs
};

/**
 * @brief Run the drone of the checks of telemetry on the laptop: a node of datalink of type
 *        FLIGHT_CONTROLLER over a UdpLink on the port of the discovery, with the telemetry of the
 *        flight controller over TELEMETRY_SLOTS records, and a thread that publishes CheckGroups
 *        each millisecond, under clocks of the laptop and a diag of its own, its logs on the
 *        standard output
 * @param discoveryPort The UDP port of the discovery, that every node of the network binds and
 *                      broadcasts to
 * @return OK once stopped, or NOT_STARTED
 * @note Blocks SIGINT and SIGTERM first, in the calling thread and in each thread made after, then
 *       runs until one of them comes. A cycle late is published all the same, with its time: no
 *       cycle is skipped. Called once, before any other thread is made.
 */
[[nodiscard]] SimCheckResult runTelemetrySimCheck(std::uint16_t discoveryPort);

} // namespace quadrille::telemetry
