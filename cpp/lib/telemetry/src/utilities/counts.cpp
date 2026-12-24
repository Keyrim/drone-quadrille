#include "telemetry/utilities/counts.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

namespace quadrille::telemetry
{

std::int16_t toCount(float value, float scale, float offset)
{
    constexpr auto MAX = static_cast<float>(std::numeric_limits<std::int16_t>::max());
    constexpr auto MIN = static_cast<float>(std::numeric_limits<std::int16_t>::min());

    const float count = (value - offset) / scale;
    if (std::isnan(count))
    {
        return 0;
    }
    if (count >= MAX)
    {
        return std::numeric_limits<std::int16_t>::max();
    }
    if (count <= MIN)
    {
        return std::numeric_limits<std::int16_t>::min();
    }
    return static_cast<std::int16_t>(std::lround(count));
}

float fromCount(std::int16_t count, float scale, float offset)
{
    return offset + (static_cast<float>(count) * scale);
}

} // namespace quadrille::telemetry
