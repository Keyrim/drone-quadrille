// attitude-replay-check: a simulated flight that was recorded, given again to the filter of
// attitude, without Gazebo. It reads the telemetry.csv of a sequence, gives the filter what it was
// given in flight, and writes how far the orientation it makes is from the exact one: a line for
// each flight of the file, with the median, the largest and the last gap, in degrees, of the tilt
// and of the heading. It exits with 0 once the file is replayed, and with 1 and the reason when it
// is refused. It grades nothing (docs/process/tests.md).
//
// Usage: attitude-replay-check <telemetry.csv>

#include "attitude/services/complementary_filter.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "filter_replay.hpp"
#include "recorded_flight.hpp"

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <chrono>
#include <cstdlib>
#include <format>
#include <fstream>
#include <iostream>
#include <span>
#include <string>
#include <vector>

namespace
{

using quadrille::attitude::FlightFigures;
using quadrille::attitude::GapFigures;

std::string lineOf(const GapFigures &gap)
{
    return std::format("{:.2f} {:.2f} {:.2f}", gap.median, gap.largest, gap.last);
}

double secondsOf(act::os::Clock::time_point time)
{
    return std::chrono::duration<double>(time.time_since_epoch()).count();
}

} // namespace

int main(int argc, char **argv)
{
    const std::span<char *> arguments(argv, static_cast<std::size_t>(argc));
    if (arguments.size() != 2)
    {
        std::cerr << "usage: attitude-replay-check <telemetry.csv>\n";
        return EXIT_FAILURE;
    }
    std::ifstream csv(arguments[1]);
    if (!csv)
    {
        std::cerr << "cannot open " << arguments[1] << '\n';
        return EXIT_FAILURE;
    }
    std::vector<quadrille::attitude::RecordedRow> rows;
    std::string error;
    if (quadrille::attitude::readRecording(csv, rows, error) !=
        quadrille::attitude::RecordingResult::OK)
    {
        std::cerr << arguments[1] << ": " << error << '\n';
        return EXIT_FAILURE;
    }

    act::timer::ManualTimerManager clock;
    quadrille::diag::StdoutLogSink sink;
    quadrille::diag::DiagManager diag({.system = clock, .logical = clock}, sink);
    if (!diag.init())
    {
        std::cerr << "the logs do not start\n";
        return EXIT_FAILURE;
    }
    quadrille::attitude::ComplementaryFilter filter;
    const std::vector<FlightFigures> flights = quadrille::attitude::replay(filter, rows, diag);
    for (const FlightFigures &flight : flights)
    {
        std::cout << std::format("{:.3f} to {:.3f} s: tilt {}, heading {} deg",
                                 secondsOf(flight.start),
                                 secondsOf(flight.end),
                                 lineOf(flight.tilt),
                                 lineOf(flight.heading));
        if (flight.notNumbers > 0)
        {
            std::cout << std::format(", {} rows are not a number", flight.notNumbers);
        }
        std::cout << '\n';
    }
    if (flights.empty())
    {
        std::cout << "no flight: the motors stay cut\n";
    }
    return EXIT_SUCCESS;
}
