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
    // The drone holds about 6 s of rows of check.fast at 100 Hz in TELEMETRY_SLOTS records, and
    // the unit test about 0.8 s in its 8
    const GroundConfig fastAt100{.entries = {{.path = "check.fast", .hz = 100}}};
    // In the programs, the first two phases make about as many records at the most, in the second
    // that a record dropped takes to come again (RELIABLE_RETRY), as the drone has slots (49.8 and
    // 64.8): the drone holds the records made meanwhile. In the first, check.fast and check.slow
    // share a rate, and the wide sample between them splits their row over two records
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
