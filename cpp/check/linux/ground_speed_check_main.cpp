// ground-speed-check: the ground end of the speed test of the whole link, on the laptop, against
// the Wi-Fi module or the flight controller board, as speed_test_settings.hpp sets the path of the
// run. It logs its report on the standard output, and exits 0 when its test passed, or when the
// ground is not on the path (docs/process/tests.md).
//
// Usage: ground-speed-check

#include "ground_speed_check.hpp"

#include <cstdlib>

int main()
{
    return quadrille::datalink::runGroundSpeedTest(QUADRILLE_DATALINK_PORT) ? EXIT_SUCCESS
                                                                            : EXIT_FAILURE;
}
