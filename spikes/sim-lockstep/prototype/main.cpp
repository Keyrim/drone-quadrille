// Sandbox: try the time on Gazebo. Edit freely, never committed.
//
//   ./build/linux/app/sandbox/sandbox [period_us] [timeout_ms]
//   LOCKSTEP=1 ./build/linux/app/sandbox/sandbox ...   (the time from the lockstep plugin, acked)
//   LOCKSTEP=udp:14600 ...                             (the same, over UDP to that port)
//
// - A Timer on the LOGICAL clock at period_us (default 1000 = 1 kHz) counts its calls.
// - A Timeout on the LOGICAL clock, restarted each time, prints when it fires (default 5000 ms).
// - A Timer on the SYSTEM clock prints a report every real second.

#include "lockstep_driver.hpp"
#include "sim/services/sim_manager.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

using namespace quadrille::time;
using namespace std::chrono_literals;

namespace
{

double seconds(Duration d)
{
    return std::chrono::duration<double>(d).count();
}

class Probe
{
  public:
    Probe(TimeManager &time, Duration period, Duration timeoutDelay)
        : m_time(time),
          m_period(period),
          m_timeoutDelay(timeoutDelay),
          m_tick(time.createTimer<LogicalClock, &Probe::onTick>(*this)),
          m_timeout(time.createTimeout<LogicalClock, &Probe::onTimeout>(*this)),
          m_report(time.createTimer<SystemClock, &Probe::onReport>(*this))
    {
    }

    void start()
    {
        m_realStart = m_time.now<SystemClock>();
        m_logicalStart = m_time.now<LogicalClock>();
        m_lastReal = m_realStart;
        m_lastLogical = m_logicalStart;
        std::printf("start: logical %.3f s, period %lld us, timeout %.3f s\n",
                    seconds(m_logicalStart.time_since_epoch()),
                    static_cast<long long>(m_period.count()), seconds(m_timeoutDelay));
        m_tick.start(m_period);
        m_timeout.start(m_timeoutDelay);
        m_report.start(1s);
    }

  private:
    // --- LOGICAL clock, in the thread of GazeboClockDriver --------------------------------
    void onTick()
    {
        const auto real = m_time.now<SystemClock>().time_since_epoch().count();
        const auto previous = m_lastTickReal.exchange(real);
        if (previous != 0)
        {
            const auto gap = real - previous;
            auto max = m_maxGap.load();
            while (gap > max && !m_maxGap.compare_exchange_weak(max, gap))
            {
            }
        }
        m_ticks.fetch_add(1);
    }

    void onTimeout()
    {
        std::printf("  >> timeout fired: real %.3f s, logical %.3f s\n",
                    seconds(m_time.now<SystemClock>() - m_realStart),
                    seconds(m_time.now<LogicalClock>() - m_logicalStart));
        m_timeout.start(m_timeoutDelay);
    }

    // --- SYSTEM clock, in the thread of SteadyClockDriver ---------------------------------
    void onReport()
    {
        const auto real = m_time.now<SystemClock>();
        const auto logical = m_time.now<LogicalClock>();
        const auto ticks = m_ticks.exchange(0);
        const auto missed = m_tick.missedPeriods();
        const auto dReal = real - m_lastReal;
        const auto dLogical = logical - m_lastLogical;
        const double expected = seconds(dLogical) / seconds(m_period);
        const auto maxGap = m_maxGap.exchange(0);

        std::printf("[real %7.3f] logical %8.3f (+%6.3f, x%5.2f) | ticks %6u / expected %8.1f"
                    " | missed +%u (total %u) | max real gap %.2f ms%s\n",
                    seconds(real - m_realStart), seconds(logical - m_logicalStart),
                    seconds(dLogical), seconds(dLogical) / seconds(dReal), ticks, expected,
                    missed - m_lastMissed, missed, static_cast<double>(maxGap) / 1000.0,
                    dLogical == Duration::zero() ? "  (logical stands still)" : "");
        std::fflush(stdout);

        m_lastReal = real;
        m_lastLogical = logical;
        m_lastMissed = missed;
    }

  private:
    TimeManager &m_time;
    Duration m_period;
    Duration m_timeoutDelay;
    Timer m_tick;
    Timeout m_timeout;
    Timer m_report;

    TimePoint<SystemClock> m_realStart{};
    TimePoint<LogicalClock> m_logicalStart{};
    TimePoint<SystemClock> m_lastReal{};
    TimePoint<LogicalClock> m_lastLogical{};
    std::uint32_t m_lastMissed{0};

    std::atomic<std::uint32_t> m_ticks{0};
    std::atomic<std::int64_t> m_lastTickReal{0};
    std::atomic<std::int64_t> m_maxGap{0};
};

} // namespace

int main(int argc, char **argv)
{
    const Duration period{argc > 1 ? std::stoll(argv[1]) : 1000};
    const Duration timeoutDelay =
        std::chrono::milliseconds{argc > 2 ? std::stoll(argv[2]) : 5000};

    const bool lockstep = std::getenv("LOCKSTEP") != nullptr;
    quadrille::sim::SimManager sim;
    const char *lockstepEnv = std::getenv("LOCKSTEP");
    const int udpPort = (lockstepEnv != nullptr && std::string{lockstepEnv}.rfind("udp:", 0) == 0)
                            ? std::stoi(std::string{lockstepEnv}.substr(4))
                            : 0;
    sandbox::LockstepClockDriver lockstepDriver{"/lockstep", udpPort};
    if (lockstep ? !lockstepDriver.init(std::chrono::seconds{5}) : !sim.init())
    {
        std::printf("init failed: no time from Gazebo (is it running? same GZ_PARTITION?)\n");
        return EXIT_FAILURE;
    }
    if (lockstep)
    {
        std::printf("lockstep: drone id %lld\n", static_cast<long long>(lockstepDriver.droneId()));
    }

    SteadyClockDriver systemClockDriver;
    TimeManager time{systemClockDriver,
                     lockstep ? static_cast<AbsClockDriver &>(lockstepDriver) : sim.logicalClockDriver()};
    if (!time.init())
    {
        std::printf("time.init() failed\n");
        return EXIT_FAILURE;
    }

    Probe probe{time, period, timeoutDelay};
    probe.start();

    for (;;)
    {
        std::this_thread::sleep_for(1h);
    }
}
