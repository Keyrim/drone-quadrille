// attitude-replay-check: a simulated flight that was recorded, given again to each filter of
// attitude, without Gazebo. It reads the telemetry.csv of a sequence, gives each filter what was
// measured in flight, and writes how far the orientation it makes is from the exact one: a line for
// each filter and each flight of the file, with the median, the largest and the last gap, in
// degrees, of the tilt and of the heading. The Kalman filter may be given another drag than that of
// the drone, a share of it, to see what a wrong one does. It exits with 0 once the file is
// replayed, and with 1 and the reason when it is refused. It grades nothing
// (docs/process/tests.md).
//
// Usage: attitude-replay-check <telemetry.csv> [--drag <share>]
//   --drag <share>  above 0, up to 10; 1 when it is not given

#include "attitude/constants/kalman_settings.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/services/kalman_filter.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "filter_replay.hpp"
#include "recorded_flight.hpp"

#include <act_os/clock.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <format>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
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

/** @brief What the arguments ask for */
struct Options
{
    std::string file; ///< The telemetry
    float drag{1.0F}; ///< The share of the drag that the Kalman filter is given
};

/** @brief The share of the drag that a text is, if it is one */
std::optional<float> dragOf(std::string_view text)
{
    constexpr float MOST = 10.0F;
    float share = 0.0F;
    const char *const end = std::to_address(text.end());
    const auto [stop, error] = std::from_chars(std::to_address(text.begin()), end, share);
    // Not one either, when it is not a number.
    const bool isInRange = share > 0.0F && share <= MOST;
    if (error != std::errc{} || stop != end || !isInRange)
    {
        return std::nullopt;
    }
    return share;
}

std::optional<Options> optionsOf(std::span<char *const> arguments)
{
    constexpr std::size_t FILE_ONLY = 2;
    constexpr std::size_t WITH_DRAG = 4;
    if (arguments.size() != FILE_ONLY && arguments.size() != WITH_DRAG)
    {
        return std::nullopt;
    }
    Options options{.file = arguments[1]};
    if (arguments.size() == WITH_DRAG)
    {
        const std::optional<float> share = dragOf(arguments[3]);
        if (std::string_view(arguments[2]) != "--drag" || !share.has_value())
        {
            return std::nullopt;
        }
        options.drag = *share;
    }
    return options;
}

/** @brief Write how far a filter was, a line for each flight */
void tell(std::string_view filter, const std::vector<FlightFigures> &flights)
{
    for (const FlightFigures &flight : flights)
    {
        std::cout << std::format("{} {:.3f} to {:.3f} s: tilt {}, heading {} deg",
                                 filter,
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
        std::cout << filter << ": no flight, the motors stay cut\n";
    }
}

} // namespace

int main(int argc, char **argv)
{
    const std::optional<Options> options =
        optionsOf(std::span<char *const>(argv, static_cast<std::size_t>(argc)));
    if (!options.has_value())
    {
        std::cerr << "usage: attitude-replay-check <telemetry.csv> [--drag <share, up to 10>]\n";
        return EXIT_FAILURE;
    }
    std::ifstream csv(options->file);
    if (!csv)
    {
        std::cerr << "cannot open " << options->file << '\n';
        return EXIT_FAILURE;
    }
    std::vector<quadrille::attitude::RecordedRow> rows;
    std::string error;
    if (quadrille::attitude::readRecording(csv, rows, error) !=
        quadrille::attitude::RecordingResult::OK)
    {
        std::cerr << options->file << ": " << error << '\n';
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
    quadrille::attitude::ComplementaryFilter simple;
    tell("simple", quadrille::attitude::replay(simple, rows, diag));
    quadrille::attitude::KalmanFilter kalman(options->drag * quadrille::attitude::DRAG);
    tell("kalman", quadrille::attitude::replay(kalman, rows, diag));
    return EXIT_SUCCESS;
}
