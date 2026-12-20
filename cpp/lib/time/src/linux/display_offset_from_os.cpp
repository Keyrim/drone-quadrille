#include "time/linux/display_offset_from_os.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <chrono>

namespace quadrille::time
{

act::os::Clock::duration DisplayOffsetFromOs(const act::timer::AbsTimerManager &system)
{
    const auto unixNow = std::chrono::duration_cast<act::os::Clock::duration>(
        std::chrono::system_clock::now().time_since_epoch());
    return unixNow - system.now().time_since_epoch();
}

} // namespace quadrille::time
