// The board check of the Wi-Fi module: runs the check of every library on the real chip, one
// after the other, and prints each result next to the value expected, on the USB serial port.

#include "datalink_check.hpp"
#include "time_check.hpp"

#include <cstdio>

extern "C" void app_main()
{
    std::printf("board check: start\n");
    // Each check runs, whatever the result of the one before.
    const bool timePassed = quadrille::time::runBoardCheck();
    const bool datalinkPassed = quadrille::datalink::runBoardCheck();
    std::printf("board check: %s\n", timePassed && datalinkPassed ? "PASSED" : "FAILED");
}
