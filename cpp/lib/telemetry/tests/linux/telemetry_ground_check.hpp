#pragma once

#include <cstdint>

namespace quadrille::telemetry
{

/**
 * @brief Run the ground of the checks of telemetry on the laptop: a node of datalink of type
 *        BACKEND over a CutLink on a UdpLink on the port of the discovery, with the telemetry of
 *        the backend, its configuration set by the phases of checkPhases(false), and its rows
 *        written to a CheckVerdict and to CSV files in `logs/`, under a time and a diag of its
 *        own, its logs on the standard output
 * @param discoveryPort The UDP port of the discovery, that every node of the network binds and
 *                      broadcasts to
 * @return true when a flight controller appeared within 60 s, each phase met its expectations,
 *         the long cut lost samples, and the verdict passed; false otherwise, and when the time,
 *         the logs or datalink did not start
 * @note Waits for the flight controller, plays the phases, each logged with its report, sets
 *       every group of the drone off, waits REORDER_WINDOW, flushes, then logs the report and the
 *       verdict: `telemetry-ground-check: PASSED` or `FAILED`. Blocks about a minute and a half.
 *       The drone, telemetry-sim-check or telemetry-board-check, sends no row before the first
 *       configuration of the run: started for it, or set off by the run before it, whole. The
 *       verdict checks one start of one drone. Called once.
 */
[[nodiscard]] bool runTelemetryGroundCheck(std::uint16_t discoveryPort);

} // namespace quadrille::telemetry
