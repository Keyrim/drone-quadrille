#include "telemetry/services/processor_telemetry.hpp"

#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The value of a count, in percent */
    constexpr float SCALE = 0.01F;

    /** @brief The whole of the processor, in percent */
    constexpr float WHOLE = 100.0F;

    /** @brief The channels of the tasks, those with no task left empty */
    std::array<ChannelSpec, ProcessorTelemetry::MAX_TASKS> channelsOf(
        std::span<const char *const> tasks)
    {
        std::array<ChannelSpec, ProcessorTelemetry::MAX_TASKS> channels{};
        std::ranges::transform(tasks.first(std::min(tasks.size(), channels.size())),
                               channels.begin(),
                               [](const char *name) {
                                   return ChannelSpec{.name = name, .unit = "%", .scale = SCALE};
                               });
        return channels;
    }

} // namespace

ProcessorTelemetry::ProcessorTelemetry(TelemetryNode &root, std::span<const char *const> tasks)
    : m_tasks(std::min(tasks.size(), MAX_TASKS)),
      m_channels(channelsOf(tasks)),
      m_group(root.createGroup("processor", NATURAL_HZ, std::span{m_channels}.first(m_tasks)))
{
}

void ProcessorTelemetry::publish(act::os::Clock::time_point time,
                                 std::uint32_t now,
                                 std::span<const std::uint32_t> runTimes)
{
    if (runTimes.size() < m_tasks)
    {
        return;
    }
    // A counter that a debugger stopped does not move: no share.
    const std::uint32_t span = now - m_previousNow;
    if (!m_hasPrevious || m_group.appliedHz() == 0 || span == 0)
    {
        keep(now, runTimes);
        return;
    }
    std::array<float, MAX_TASKS> shares{};
    for (std::size_t i = 0; i < m_tasks; ++i)
    {
        const std::uint32_t ran = runTimes[i] - m_previous.at(i);
        shares.at(i) = WHOLE * static_cast<float>(ran) / static_cast<float>(span);
    }
    // The counters before move only when the sample is kept, as those of datalink: the shares of a
    // lower rate are over the whole interval.
    if (m_group.publish(time, std::span<const float>{shares}.first(m_tasks)))
    {
        keep(now, runTimes);
    }
}

void ProcessorTelemetry::keep(std::uint32_t now, std::span<const std::uint32_t> runTimes)
{
    m_hasPrevious = true;
    m_previousNow = now;
    std::ranges::copy(runTimes.first(m_tasks), m_previous.begin());
}

} // namespace quadrille::telemetry
