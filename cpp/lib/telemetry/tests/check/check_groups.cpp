#include "check_groups.hpp"

#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string_view>

namespace quadrille::telemetry
{

namespace
{

    constexpr std::int64_t MICROSECONDS_PER_MS = 1000;

    /** @brief The length of a tooth of the sawtooth, in milliseconds: from the minimum of
     *         std::int16_t at its first millisecond to the maximum at its last */
    constexpr std::int64_t TOOTH_MS = 1000;

    /** @brief The shift along the tooth from a channel to the next, in milliseconds */
    constexpr std::int64_t CHANNEL_SHIFT_MS = 137;

    /** @brief The shift along the tooth from a group to the next, in milliseconds */
    constexpr std::int64_t GROUP_SHIFT_MS = 331;

    constexpr std::int64_t COUNT_MIN = std::numeric_limits<std::int16_t>::min();
    constexpr std::int64_t COUNT_SPAN = std::numeric_limits<std::int16_t>::max() - COUNT_MIN;

    /** @brief The quotient rounded down, so that a negative time falls in its millisecond */
    std::int64_t floorDivide(std::int64_t value, std::int64_t divisor)
    {
        std::int64_t quotient = value / divisor;
        if (value % divisor < 0)
        {
            --quotient;
        }
        return quotient;
    }

    /** @brief The number of a group of the check, for its shift; none for another path */
    std::optional<std::int64_t> groupNumber(std::string_view group)
    {
        if (group == CheckGroups::FAST_PATH)
        {
            return 0;
        }
        if (group == CheckGroups::WIDE_PATH)
        {
            return 1;
        }
        if (group == CheckGroups::SLOW_PATH)
        {
            return 2;
        }
        return std::nullopt;
    }

    /** @brief Compute the value each channel of a group has at a time */
    template <std::size_t N>
    void valuesAt(std::string_view path,
                  const std::array<ChannelSpec, N> &channels,
                  time::TimePoint<time::LogicalClock> time,
                  std::array<float, N> &values)
    {
        for (std::size_t channel = 0; channel < N; ++channel)
        {
            values.at(channel) =
                static_cast<float>(expectedCount(path, channel, time.time_since_epoch().count())) *
                channels.at(channel).scale;
        }
    }

} // namespace

CheckGroups::CheckGroups(TelemetryNode &root)
    : m_node(root.createNode("check")),
      m_fast(m_node.createGroup("fast", FAST_HZ, FAST_CHANNELS)),
      m_wide(m_node.createGroup("wide", WIDE_HZ, WIDE_CHANNELS)),
      m_slow(m_node.createGroup("slow", SLOW_HZ, SLOW_CHANNELS))
{
}

void CheckGroups::publish(time::TimePoint<time::LogicalClock> origin, std::uint32_t cycle)
{
    prepare(origin, cycle);
    publishPrepared();
}

void CheckGroups::prepare(time::TimePoint<time::LogicalClock> origin, std::uint32_t cycle)
{
    m_time = origin + std::chrono::milliseconds{cycle};
    m_wideDue = cycle % (FAST_HZ / WIDE_HZ) == 0;
    m_slowDue = cycle % (FAST_HZ / SLOW_HZ) == 0;
    valuesAt(FAST_PATH, FAST_CHANNELS, m_time, m_fastValues);
    if (m_wideDue)
    {
        valuesAt(WIDE_PATH, WIDE_CHANNELS, m_time, m_wideValues);
    }
    if (m_slowDue)
    {
        valuesAt(SLOW_PATH, SLOW_CHANNELS, m_time, m_slowValues);
    }
}

void CheckGroups::publishPrepared()
{
    m_fast.publish(m_time, m_fastValues);
    if (m_wideDue)
    {
        m_wide.publish(m_time, m_wideValues);
    }
    if (m_slowDue)
    {
        m_slow.publish(m_time, m_slowValues);
    }
}

std::int16_t expectedCount(std::string_view group, std::size_t channel, std::int64_t timeUs)
{
    const std::optional<std::int64_t> number = groupNumber(group);
    if (!number.has_value())
    {
        return 0;
    }
    const std::int64_t shifted = floorDivide(timeUs, MICROSECONDS_PER_MS) +
                                 (*number * GROUP_SHIFT_MS) +
                                 (static_cast<std::int64_t>(channel) * CHANNEL_SHIFT_MS);
    const std::int64_t phase = shifted - (floorDivide(shifted, TOOTH_MS) * TOOTH_MS);
    return static_cast<std::int16_t>(COUNT_MIN + (phase * COUNT_SPAN / (TOOTH_MS - 1)));
}

} // namespace quadrille::telemetry
