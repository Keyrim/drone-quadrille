#pragma once

#include <act_timer/timer.hpp>

#include <variant>

namespace quadrille::telemetry
{

/** @brief Start the retries of the store: posted by its constructor */
struct ConfigStoreStart
{
};

/** @brief A retry is due: posted by the call of the periodic timer */
struct ConfigRetryDue
{
    act::timer::Timer::StartId start{0}; ///< The number of the start that gave the call
};

/** @brief What TelemetryConfigStore posts to its active object, from its timer and its
 *         constructor */
using ConfigStoreEvent = std::variant<ConfigStoreStart, ConfigRetryDue>;

} // namespace quadrille::telemetry
