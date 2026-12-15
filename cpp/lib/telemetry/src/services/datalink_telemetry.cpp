#include "telemetry/services/datalink_telemetry.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

namespace quadrille::telemetry
{

namespace
{

    /** @brief The most a channel holds: a count is a std::int16_t */
    constexpr std::uint32_t MOST = std::numeric_limits<std::int16_t>::max();

    /** @brief The names of the nodes of the links, string literals: the tree keeps them */
    constexpr std::array<const char *, datalink::MAX_LINKS> LINK_NAMES{"link0", "link1"};

    constexpr std::array<ChannelSpec, 5> TRANSPORT{
        {{.name = "cobs", .unit = "count", .scale = 1.0F},
         {.name = "crc", .unit = "count", .scale = 1.0F},
         {.name = "oversize", .unit = "count", .scale = 1.0F},
         {.name = "lostbyte", .unit = "count", .scale = 1.0F},
         {.name = "lineerr", .unit = "count", .scale = 1.0F}}};

    constexpr std::array<ChannelSpec, 5> LAYER{
        {{.name = "failed", .unit = "count", .scale = 1.0F},
         {.name = "winfull", .unit = "count", .scale = 1.0F},
         {.name = "nack", .unit = "count", .scale = 1.0F},
         {.name = "dup", .unit = "count", .scale = 1.0F},
         {.name = "rxfull", .unit = "count", .scale = 1.0F}}};

    constexpr std::array<ChannelSpec, 5> NODE{
        {{.name = "noroute", .unit = "count", .scale = 1.0F},
         {.name = "unknown", .unit = "count", .scale = 1.0F},
         {.name = "malform", .unit = "count", .scale = 1.0F},
         {.name = "tblfull", .unit = "count", .scale = 1.0F},
         {.name = "notaken", .unit = "count", .scale = 1.0F}}};

    constexpr std::array<ChannelSpec, 2> RELIABLE{
        {{.name = "logfull", .unit = "count", .scale = 1.0F},
         {.name = "tlmfull", .unit = "count", .scale = 1.0F}}};

    /** @brief The events between two readings of a counter, saturated; a counter that went back
     *         counts as a jump, saturated too */
    float delta(std::uint32_t now, std::uint32_t before)
    {
        return static_cast<float>(std::min<std::uint32_t>(now - before, MOST));
    }

} // namespace

DatalinkTelemetry::Made::Made(TelemetryNode &parent,
                              const char *name,
                              std::span<const ChannelSpec> channels)
    : group(parent.createGroup(name, NATURAL_HZ, channels))
{
}

DatalinkTelemetry::Link::Link(TelemetryNode &parent, const char *name)
    : node(parent.createNode(name)),
      transport(node, "transport", TRANSPORT),
      layer(node, "layer", LAYER)
{
}

DatalinkTelemetry::DatalinkTelemetry(TelemetryNode &root, std::size_t links)
    : m_node(root.createNode("datalink")),
      m_links(std::min(links, datalink::MAX_LINKS))
{
    for (std::size_t i = 0; i < m_links; ++i)
    {
        m_link.at(i).emplace(m_node, LINK_NAMES.at(i));
    }
    m_nodeGroup.emplace(m_node, "node", NODE);
    m_reliable.emplace(m_node, "reliable", RELIABLE);
}

void DatalinkTelemetry::publish(time::TimePoint<time::LogicalClock> time,
                                const datalink::DatalinkCounters &counters,
                                const datalink::ReliableCounters &logs,
                                const datalink::ReliableCounters &samples)
{
    for (std::size_t i = 0; i < m_links; ++i)
    {
        const datalink::TransportCounters &now = counters.transport.at(i);
        const datalink::TransportCounters &before = m_previous.transport.at(i);
        m_link.at(i)->transport.group.publish(time,
                                              {delta(now.droppedCobs, before.droppedCobs),
                                               delta(now.droppedCrc, before.droppedCrc),
                                               delta(now.droppedOversize, before.droppedOversize),
                                               delta(now.lostBytes, before.lostBytes),
                                               delta(now.lineErrors, before.lineErrors)});
        const datalink::LinkLayerCounters &layerNow = counters.link.at(i);
        const datalink::LinkLayerCounters &layerBefore = m_previous.link.at(i);
        m_link.at(i)->layer.group.publish(
            time,
            {delta(layerNow.failedAfterRetries, layerBefore.failedAfterRetries),
             delta(layerNow.refusedWindowFull, layerBefore.refusedWindowFull),
             delta(layerNow.refusedNack, layerBefore.refusedNack),
             delta(layerNow.duplicates, layerBefore.duplicates),
             delta(counters.receivedQueueFull.at(i), m_previous.receivedQueueFull.at(i))});
    }
    m_nodeGroup->group.publish(time,
                               {delta(counters.node.noRoute, m_previous.node.noRoute),
                                delta(counters.node.unknownSource, m_previous.node.unknownSource),
                                delta(counters.node.malformed, m_previous.node.malformed),
                                delta(counters.node.tableFull, m_previous.node.tableFull),
                                delta(counters.notTaken, m_previous.notTaken)});
    m_reliable->group.publish(time,
                              {delta(logs.refusedFull, m_previousLogs.refusedFull),
                               delta(samples.refusedFull, m_previousSamples.refusedFull)});
    m_previous = counters;
    m_previousLogs = logs;
    m_previousSamples = samples;
}

} // namespace quadrille::telemetry
