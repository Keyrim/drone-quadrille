#pragma once

#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::telemetry
{

/** @brief What the manager of telemetry counts since its start */
struct TelemetryStats
{
    std::uint32_t config{};       ///< The number of the configuration applied; 0 before any
    std::uint32_t samplesLost{};  ///< Since the start, every cause
    std::uint32_t queueDropped{}; ///< Of samplesLost: dropped by the queue full
    std::uint32_t recordsSent{};  ///< The records the uplink took
    time::Duration longestSend{}; ///< The longest call of sendSamples()
};

} // namespace quadrille::telemetry
