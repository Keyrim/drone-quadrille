// telemetry-sim-check: the drone of the checks of telemetry, on the laptop, the ground being
// telemetry-ground-check. It publishes the groups of the check each millisecond, at the rates the
// ground sets, until SIGINT or SIGTERM (docs/process/tests.md).
//
// Usage: telemetry-sim-check

#include "telemetry_sim_check.hpp"

#include <cstdlib>

int main()
{
    return quadrille::telemetry::runTelemetrySimCheck(QUADRILLE_DATALINK_PORT) ==
                   quadrille::telemetry::SimCheckResult::OK
               ? EXIT_SUCCESS
               : EXIT_FAILURE;
}
