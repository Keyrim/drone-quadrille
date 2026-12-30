#include "check_phases.hpp"

#include "telemetry/linux/ground_config.hpp"

#include <act_os/clock.hpp>

#include <chrono>
#include <vector>

namespace quadrille::telemetry
{

std::vector<CheckPhase> checkPhases(bool shortened)
{
    using std::chrono::milliseconds;
    using std::chrono::seconds;

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the rates
    // and the lengths of the phases are the data of the check

    // The length of the program, or the shortened one of the unit test. The time after a cut
    // lets the rows that the drone held reach the ground and be written, a REORDER_WINDOW later.
    const auto pick = [shortened](act::os::Clock::duration program, act::os::Clock::duration test) {
        return shortened ? test : program;
    };
    // In a cut, the drone holds about 6 s of check.fast at 100 Hz in the 8 blocks of
    // telemetry-sim-check, 9 s in the 12 of the board, and 3 s in the 3 of the unit test
    // (estimateSecondsHeld())
    const GroundConfig fastAt100{.entries = {{.path = "check.fast", .hz = 100}}};
    // In the first phase, check.fast and check.slow share a rate: their samples are in one row
    return {
        {.name = "all of the rates",
         .config = {.entries = {{.path = "check", .hz = 50}, {.path = "check.wide", .hz = 25}}},
         .applied = {50, 25, 50},
         .length = pick(seconds{5}, seconds{1})},
        {.name = "each its rate",
         .config = {.entries = {{.path = "check.fast", .hz = 1000},
                                {.path = "check.wide", .hz = 5},
                                {.path = "check.slow", .hz = 0}}},
         .applied = {1000, 5, 0},
         .length = pick(seconds{5}, seconds{1})},
        {.name = "off",
         .config = {.entries = {{.path = "root", .hz = 0}}},
         .applied = {0, 0, 0},
         .length = pick(seconds{2}, seconds{1})},
        {.name = "a short cut",
         .config = fastAt100,
         .applied = {100, 0, 0},
         .length = pick(seconds{10}, seconds{2}),
         .cutAt = pick(seconds{2}, milliseconds{500}),
         .cutFor = pick(seconds{3}, milliseconds{500})},
        {.name = "a long cut",
         .config = fastAt100,
         .applied = {100, 0, 0},
         .length = pick(seconds{35}, seconds{8}),
         .cutAt = pick(seconds{5}, seconds{1}),
         .cutFor = pick(seconds{25}, seconds{5}),
         .lostExpected = true},
    };

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)
}

} // namespace quadrille::telemetry
