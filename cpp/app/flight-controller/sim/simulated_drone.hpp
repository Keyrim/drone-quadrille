#pragma once

#include "abs_sim_pilot.hpp"
#include "flying_filter.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string_view>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille
{

/**
 * @brief Makes the pilot of a simulated drone, given what outlives it: the clocks, the logical one
 *        being the time of Gazebo, and the logs
 */
using PilotMaker = std::function<std::unique_ptr<AbsSimPilot>(time::Clocks, diag::DiagManager &)>;

/** @brief How a simulated drone ended */
enum class RunResult : std::uint8_t
{
    OK,          ///< Its pilot said that the flight is over
    INTERRUPTED, ///< SIGINT or SIGTERM came first
    FAILED       ///< It did not start, its link with Gazebo ended, or its pilot failed
};

/**
 * @brief Run a simulated drone, whole but for its pilot, until its pilot, a signal, or the end of
 *        its link with Gazebo ends it
 * @note Called once, by main(), before any thread is made: it blocks SIGINT and SIGTERM, to wait
 *       for them.
 * @param program The name of the program, for its messages
 * @param flying The filter whose attitude flies the drone; the other one is given the same
 *        measures, and only its angles are published
 * @param makePilot Called once, unless the drone did not start before it, in this thread
 * @return How it ended; everything it started is stopped
 */
[[nodiscard]] RunResult runSimulatedDrone(std::string_view program,
                                          FlyingFilter flying,
                                          const PilotMaker &makePilot);

} // namespace quadrille
