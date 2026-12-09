// The board check of the Wi-Fi module: runs the check of every library on the real chip, one
// after the other, and prints each result next to the value expected, on the USB serial port. The
// speed test of the UART link needs the flight controller board wired and running its test
// program, or it prints that no peer came.

#include "datalink_check.hpp"
#include "time_check.hpp"

#include <cstdio>

extern "C" void app_main()
{
    std::printf("board check: start\n");
    // Each check runs, whatever the result of the one before.
    const bool timePassed = quadrille::time::runBoardCheck();
    const bool datalinkPassed = quadrille::datalink::runBoardCheck();
    const bool speedPassed = quadrille::datalink::runUartSpeedTest();
    std::printf("board check: %s\n",
                timePassed && datalinkPassed && speedPassed ? "PASSED" : "FAILED");
}
