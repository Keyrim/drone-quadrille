// telemetry-ground-check: the ground of the checks of telemetry, on the laptop, against
// telemetry-sim-check or telemetry-board-check. It sets the configurations of the phases, cuts its
// link, checks every row, writes them to CSV files in logs/, logs each phase with its report, and
// exits 0 when the check passed (docs/process/tests.md).
//
// Usage: telemetry-ground-check

#include "telemetry_ground_check.hpp"

#include <cstdlib>

int main()
{
    return quadrille::telemetry::runTelemetryGroundCheck(QUADRILLE_DATALINK_PORT) ? EXIT_SUCCESS
                                                                                  : EXIT_FAILURE;
}
