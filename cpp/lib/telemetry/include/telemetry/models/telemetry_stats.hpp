#pragma once

#include <cstdint>

namespace quadrille::telemetry
{

/** @brief What the manager of telemetry counts since its start */
struct TelemetryStats
{
    std::uint32_t config{};      ///< The number of the configuration applied; 0 before any
    std::uint32_t samplesLost{}; ///< Since the start, every cause
    std::uint32_t blocksSent{};  ///< The blocks of samples given to the uplink
};

} // namespace quadrille::telemetry
