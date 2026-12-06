// flight-controller, sim variant: the flight software on the laptop, the hardware played by
// Gazebo.

#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "sim/services/sim_manager.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"

#include <cstdlib>
#include <thread>

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). The logical clock is the simulated time of Gazebo; the system clock stays real
    // time.
    quadrille::sim::SimManager sim;
    if (!sim.init())
    {
        return EXIT_FAILURE;
    }

    quadrille::time::SteadyClockDriver systemClockDriver;
    quadrille::time::TimeManager time{systemClockDriver, sim.logicalClockDriver()};
    if (!time.init())
    {
        return EXIT_FAILURE;
    }
    time.setDisplayOffset(systemClockDriver.displayOffsetFromOs());

    quadrille::diag::StdoutLogSink logSink;
    quadrille::diag::DiagManager diag{time, logSink};
    if (!diag.init())
    {
        return EXIT_FAILURE;
    }
    diag.rootLogger().info() << "flight-controller-sim started";

    // Nothing else runs yet: the threads of the clocks do the work.
    for (;;)
    {
        std::this_thread::sleep_for(std::chrono::hours{1});
    }
}
