// telemetry-load-check: the ground of the check of the load of telemetry, on the laptop, against
// telemetry-sim-check or telemetry-board-check. It turns wide groups on at 1000 Hz, each 142 KB of
// counts a second, measures what comes, checks every value, and exits 0 when none is lost
// (docs/process/tests.md).
//
// Usage: telemetry-load-check [seconds, 20 by default] [groups, 1 to 7, 7 by default]

#include "load_groups.hpp"
#include "telemetry_load_check.hpp"

#include <charconv>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <span>
#include <string_view>
#include <system_error>

namespace
{

constexpr int DEFAULT_SECONDS = 20;
constexpr int MOST_SECONDS = 86400; ///< A day

/** @brief Read a number between 1 and a bound @return It; 0 for another text */
int readNumber(std::string_view text, int most)
{
    int number = 0;
    const char *const end = std::to_address(text.end());
    const std::from_chars_result read = std::from_chars(std::to_address(text.begin()), end, number);
    return read.ec == std::errc{} && read.ptr == end && number >= 1 && number <= most ? number : 0;
}

} // namespace

int main(int argc, char **argv)
{
    using quadrille::telemetry::LoadGroups;
    const std::span<char *> args{argv, static_cast<std::size_t>(argc)};
    const int seconds = args.size() > 1 ? readNumber(args[1], MOST_SECONDS) : DEFAULT_SECONDS;
    constexpr int MOST_GROUPS = static_cast<int>(LoadGroups::GROUPS);
    const int groups = args.size() > 2 ? readNumber(args[2], MOST_GROUPS) : MOST_GROUPS;
    if (seconds == 0 || groups == 0)
    {
        std::cerr << "usage: telemetry-load-check [seconds] [groups, 1 to " << MOST_GROUPS << "]\n";
        return EXIT_FAILURE;
    }
    return quadrille::telemetry::runTelemetryLoadCheck(QUADRILLE_DATALINK_PORT,
                                                       {.groups = static_cast<std::size_t>(groups),
                                                        .length = std::chrono::seconds{seconds}})
               ? EXIT_SUCCESS
               : EXIT_FAILURE;
}
