#include "load_groups.hpp"

#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace quadrille::telemetry
{

namespace
{

    /** @brief Make the groups in their places: a group is neither copied nor moved */
    template <std::size_t... INDEX>
    std::array<TelemetryGroup, LoadGroups::GROUPS> makeGroups(TelemetryNode &node,
                                                              std::index_sequence<INDEX...> /*all*/)
    {
        return {node.createGroup(LoadGroups::NAMES.at(INDEX),
                                 LoadGroups::HZ,
                                 LoadGroups::CHANNEL_SPECS)...};
    }

} // namespace

LoadGroups::LoadGroups(TelemetryNode &root)
    : m_node(root.createNode("load")),
      m_groups(makeGroups(m_node, std::make_index_sequence<GROUPS>{}))
{
}

void LoadGroups::prepare(act::os::Clock::time_point time)
{
    m_time = time;
    const std::int64_t timeUs =
        std::chrono::duration_cast<std::chrono::microseconds>(time.time_since_epoch()).count();
    // The counts of a group follow each other by one step: one addition a channel.
    const auto step = static_cast<std::uint16_t>(loadCount(0, 1, 0));
    for (std::size_t group = 0; group < GROUPS; ++group)
    {
        m_isPrepared.at(group) = m_groups.at(group).appliedHz() != 0;
        if (!m_isPrepared.at(group))
        {
            continue;
        }
        auto count = static_cast<std::uint16_t>(loadCount(group, 0, timeUs));
        for (float &value : m_values.at(group))
        {
            value =
                static_cast<float>(static_cast<std::int16_t>(count)) * CHANNEL_SPECS.front().scale;
            count = static_cast<std::uint16_t>(count + step);
        }
    }
}

void LoadGroups::publishPrepared()
{
    for (std::size_t group = 0; group < GROUPS; ++group)
    {
        if (m_isPrepared.at(group))
        {
            m_groups.at(group).publish(m_time, m_values.at(group));
        }
    }
}

} // namespace quadrille::telemetry
