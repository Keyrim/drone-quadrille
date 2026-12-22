#pragma once

#include <cstdint>

namespace quadrille::telemetry
{

/**
 * @brief The count of a value: the value less the offset, divided by the scale, rounded to the
 *        nearest
 * @param value The value of a channel
 * @param scale The value of one count
 * @param offset The value of the count 0
 * @return The count, saturated at the bounds of std::int16_t; 0 for a NaN
 */
[[nodiscard]] std::int16_t toCount(float value, float scale, float offset);

/**
 * @brief The value of a count
 * @param count A count
 * @param scale The value of one count
 * @param offset The value of the count 0
 * @return The offset plus the count times the scale
 */
[[nodiscard]] float fromCount(std::int16_t count, float scale, float offset);

} // namespace quadrille::telemetry
