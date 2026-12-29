#include "telemetry/utilities/counts.hpp"

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/channel_spec.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>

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

void writeCounts(std::span<const float> values,
                 std::span<const ChannelSpec> channels,
                 std::span<std::byte> out)
{
    static_assert(std::endian::native == std::endian::little, "the counts are little-endian");
    std::byte *to = out.data();
    for (std::size_t channel = 0; channel < out.size() / CHANNEL_COUNT_SIZE; ++channel)
    {
        const ChannelSpec &spec = channels[channel];
        const std::int16_t count = toCount(values[channel], spec.scale, spec.offset);
        std::memcpy(to, &count, sizeof count);
        to += CHANNEL_COUNT_SIZE; // NOLINT(*-pointer-arithmetic): within out, by the loop
    }
}

float fromCount(std::int16_t count, float scale, float offset)
{
    return offset + (static_cast<float>(count) * scale);
}

} // namespace quadrille::telemetry
