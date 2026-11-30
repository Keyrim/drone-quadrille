// The board check of the Wi-Fi module: runs the check of every library on the real chip, one
// after the other, and prints each result next to the value expected, on the USB serial port.

#include "time_check.hpp"

#include <cstdio>

extern "C" void app_main()
{
    std::printf("board check: start\n");
    const bool passed = quadrille::time::runBoardCheck();
    std::printf("board check: %s\n", passed ? "PASSED" : "FAILED");
}
