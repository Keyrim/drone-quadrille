#pragma once

#include <act_os/clock.hpp>

#include <chrono>

namespace quadrille::esc
{

/** @brief How long a command holds with no new one, before the motors are stopped */
inline constexpr act::os::Clock::duration COMMAND_HOLD{std::chrono::milliseconds{30}};

/** @brief The time from the start of a frame to the next one, with no new command */
inline constexpr act::os::Clock::duration FRAME_PERIOD{std::chrono::microseconds{220}};

} // namespace quadrille::esc
