#include "time/linux/display_offset_from_os.hpp"

#include <act_os/clock.hpp>
#include <act_timer/timer_manager.hpp>

#include <gtest/gtest.h>

#include <chrono>

namespace quadrille::time
{
namespace
{

    using act::os::Clock;
    using std::chrono_literals::operator""ms;

    TEST(DisplayOffsetFromOs, IsTheTimeOfUnixAtTheZeroOfTheClock)
    {
        act::timer::TimerManager timers;
        timers.start({.name = "timers"});

        const Clock::duration offset = DisplayOffsetFromOs(timers);
        const Clock::duration unixNow = std::chrono::duration_cast<Clock::duration>(
            std::chrono::system_clock::now().time_since_epoch());

        EXPECT_LE(std::chrono::abs(offset + timers.now().time_since_epoch() - unixNow),
                  Clock::duration{10ms});
        timers.stop();
    }

} // namespace
} // namespace quadrille::time
