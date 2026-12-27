#pragma once

#include <cstdint>
#include <optional>
#include <span>

namespace quadrille
{

/** @brief The filter of attitude that flies the simulated drone; the other one is observed */
enum class FlyingFilter : std::uint8_t
{
    SIMPLE, ///< ComplementaryFilter
    KALMAN  ///< KalmanFilter
};

/**
 * @brief The filter that arguments ask for: `--filter simple` or `--filter kalman`
 * @param arguments Those of the program that are left for it, without its name
 * @return SIMPLE without any; none when they are anything else
 */
[[nodiscard]] std::optional<FlyingFilter> flyingFilterOf(std::span<char *const> arguments);

} // namespace quadrille
