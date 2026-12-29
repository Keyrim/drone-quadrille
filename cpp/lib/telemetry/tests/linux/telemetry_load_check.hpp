#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>

namespace quadrille::telemetry
{

/** @brief What the check of the load asks the drone, and for how long */
struct LoadCheckOptions
{
    std::size_t groups{};        ///< The groups of LoadGroups turned on, 1 to LoadGroups::GROUPS
    std::chrono::seconds length; ///< The time they are on
};

/**
 * @brief Run the ground of the check of the load on the laptop: a node of datalink of type BACKEND
 *        with the telemetry of the backend, which turns groups of LoadGroups on, then measures what
 *        comes and checks every value of it
 * @param discoveryPort The UDP port of the discovery, that every node of the network binds and
 *                      broadcasts to
 * @param options What it asks, and for how long
 * @return true when a flight controller appeared within 60 s, applied the rates within 5 s,
 *         and every sample came with its values, none lost; false otherwise, and when the time, the
 *         logs or datalink did not start
 * @note Logs the counts of the load received each second, in KB/s of 1000 bytes, then sets every
 *       group of the drone off, and logs the mean and the verdict: `telemetry-load-check: PASSED`
 *       or `FAILED`. Called once.
 */
[[nodiscard]] bool runTelemetryLoadCheck(std::uint16_t discoveryPort,
                                         const LoadCheckOptions &options);

} // namespace quadrille::telemetry
