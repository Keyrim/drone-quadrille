#pragma once

#include <act_timer/abs_timer_manager.hpp>

namespace quadrille::time
{

/**
 * @brief Check the timers on the Wi-Fi module: a timer manager on the real chip; prints each
 *        result next to the value expected
 * @param timers The manager, started, whose thread has a higher priority than the caller
 * @return true if every result is the one expected
 * @note Blocks for about 2.2 s; called once, from app_main().
 */
bool runBoardCheck(act::timer::AbsTimerManager &timers);

} // namespace quadrille::time
