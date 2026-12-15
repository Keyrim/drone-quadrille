#pragma once

#include "telemetry/linux/ground_config.hpp"
#include "time/types/clocks.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace quadrille::telemetry
{

/**
 * @brief A phase of the checks of telemetry: the configuration the ground sets, what the drone
 *        must apply, how long it lasts, and the cut of the link it makes
 * @note Each phase sets its configuration, waits for the rates it applies to be described, at
 *       most a second, cuts the link at `cutAt` for `cutFor`, and ends `length` after it was
 *       set. At its end, the samples lost the rows tell grew only if `lostExpected`; when it is
 *       set, they grew by the end of the check, once the rows the drone held are written.
 */
struct CheckPhase
{
    std::string name;                       ///< What it checks, for the logs
    GroundConfig config;                    ///< The configuration the ground sets
    std::array<std::uint16_t, 3> applied{}; ///< The rates of check.fast, check.wide, check.slow
    time::Duration length{};                ///< From the setting of its configuration
    time::Duration cutAt{};                 ///< From the start of the phase
    time::Duration cutFor{};                ///< 0: no cut
    bool lostExpected{};                    ///< The cut is longer than the drone holds
};

/**
 * @brief Get the phases of the checks of telemetry, in their order: every group on, each at its
 *        own rate, every group off, a cut the drone holds, a cut it does not hold
 * @param shortened True for the lengths of the unit test, which holds 8 records of samples for a
 *                  cut; false for those of telemetry-ground-check, against a drone that holds
 *                  TELEMETRY_SLOTS
 * @return The phases
 */
[[nodiscard]] std::vector<CheckPhase> checkPhases(bool shortened);

} // namespace quadrille::telemetry
