#pragma once

#include <cstdint>

namespace quadrille::telemetry
{

/**
 * @brief The count of a value: the value divided by the scale, rounded to the nearest
 * @param value The value of a channel
 * @param scale The value of one count
 * @return The count, saturated at the bounds of std::int16_t; 0 for a NaN
 */
[[nodiscard]] std::int16_t toCount(float value, float scale);

/**
 * @brief The value of a count
 * @param count A count
 * @param scale The value of one count
 * @return The count times the scale
 */
[[nodiscard]] float fromCount(std::int16_t count, float scale);

} // namespace quadrille::telemetry
