#pragma once

#include <act_timer/timer.hpp>

#include <variant>

namespace quadrille::telemetry
{

/** @brief Start the passes of telemetry: posted by init() */
struct TelemetryStart
{
};

/** @brief A pass is due: posted by the call of the periodic timer */
struct TelemetryPassDue
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief A configuration is whole: posted by takeConfigPart(), so that it is applied at once */
struct TelemetryConfigWhole
{
};

/** @brief What telemetry posts to its active object, from its timer, init() and the datalink
 *         thread that takes the configuration */
using TelemetryEvent = std::variant<TelemetryStart, TelemetryPassDue, TelemetryConfigWhole>;

} // namespace quadrille::telemetry
