#pragma once

#include <act_timer/timer.hpp>

#include <variant>

namespace quadrille::telemetry
{

/** @brief Start the polls of the file: posted by TelemetryConfigFile::start() */
struct ConfigFileStart
{
};

/** @brief A poll is due: posted by the call of the periodic timer */
struct ConfigPollDue
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief What TelemetryConfigFile posts to its active object, from its timer and start() */
using ConfigFileEvent = std::variant<ConfigFileStart, ConfigPollDue>;

} // namespace quadrille::telemetry
