// flight-controller, sim variant, flown by a file: the simulated drone of flight-controller-sim,
// with a scripted radio in the place of the one of the pilot. It plays the sequence of its file
// (docs/process/sequences.md) once, as soon as the drone has joined Gazebo, and logs each step at
// the time of Gazebo where it starts. The file is read, and refused if it must be, before Gazebo is
// joined. It logs that it is ready once the backend has configured its telemetry: started on a
// paused Gazebo, let go from then on, it records the whole flight. It returns 0 at the end of the
// sequence, whatever became of the drone, and 1 when the file is refused, when the telemetry is not
// configured in time, when there is no Gazebo or when the link with it ends, or at a SIGINT or a
// SIGTERM before the end.
//
// Usage: flight-controller-scripted <sequence file> [--filter simple|kalman]
//   --filter  the filter of attitude that flies, simple when it is not given; the other one is
//             observed, its angles published only

#include "flying_filter.hpp"
#include "rc/linux/rc_sequence.hpp"
#include "rc/linux/rc_sequence_yaml.hpp"
#include "scripted_pilot.hpp"
#include "simulated_drone.hpp"
#include "time/types/clocks.hpp"

#include <cstddef>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace
{

constexpr std::string_view PROGRAM = "flight-controller-scripted";

/** @brief The text of a file; none when it cannot be read, a folder for instance */
std::optional<std::string> textOf(const std::string &path)
{
    const std::ifstream file{path, std::ios::binary};
    if (!file)
    {
        return std::nullopt;
    }
    try
    {
        // The buffer of the stream throws when a read fails.
        return std::string{std::istreambuf_iterator<char>{file.rdbuf()},
                           std::istreambuf_iterator<char>{}};
    }
    catch (const std::exception &)
    {
        return std::nullopt;
    }
}

} // namespace

int main(int argc, char **argv)
{
    // Its name, then the file, then the option.
    const std::span<char *const> args{argv, static_cast<std::size_t>(argc)};
    const std::optional<quadrille::FlyingFilter> flying =
        args.size() < 2 ? std::nullopt : quadrille::flyingFilterOf(args.subspan(2));
    if (!flying.has_value())
    {
        std::cerr << "usage: " << PROGRAM << " <sequence file> [--filter simple|kalman]\n";
        return EXIT_FAILURE;
    }
    const std::string path{args[1]};
    const std::optional<std::string> text = textOf(path);
    if (!text.has_value())
    {
        std::cerr << PROGRAM << ": cannot read " << path << '\n';
        return EXIT_FAILURE;
    }
    quadrille::rc::RcSequence sequence;
    std::string error;
    if (quadrille::rc::parseRcSequence(*text, sequence, error) != quadrille::rc::SequenceResult::OK)
    {
        std::cerr << PROGRAM << ": " << path << ": " << error << '\n';
        return EXIT_FAILURE;
    }

    const quadrille::RunResult result = quadrille::runSimulatedDrone(
        PROGRAM,
        *flying,
        [&sequence](quadrille::time::Clocks clocks, quadrille::diag::DiagManager &diag) {
            return std::make_unique<quadrille::ScriptedPilot>(clocks, diag, sequence.steps);
        });
    if (result == quadrille::RunResult::INTERRUPTED)
    {
        // No logs any more: they ended with the drone.
        std::cerr << PROGRAM << ": interrupted before the end of the sequence\n";
    }
    return result == quadrille::RunResult::OK ? EXIT_SUCCESS : EXIT_FAILURE;
}
