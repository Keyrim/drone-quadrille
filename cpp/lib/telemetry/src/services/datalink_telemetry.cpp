#include "telemetry/services/datalink_telemetry.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/bulk_counters.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/link_layer_counters.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "datalink/models/transport_counters.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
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

    constexpr std::array<ChannelSpec, 1> RELIABLE{
        {{.name = "logfull", .unit = "count", .scale = 1.0F}}};

    constexpr std::array<ChannelSpec, 2> BULK{{{.name = "sent", .unit = "count", .scale = 1.0F},
                                               {.name = "resent", .unit = "count", .scale = 1.0F}}};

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
    m_bulk.emplace(m_node, "bulk", BULK);
}

void DatalinkTelemetry::publish(act::os::Clock::time_point time,
                                const datalink::DatalinkCounters &counters,
                                const datalink::ReliableCounters &logs,
                                const datalink::BulkCounters &samples)
{
    if (!m_nodeGroup.has_value() || !m_reliable.has_value() || !m_bulk.has_value())
    {
        return;
    }
    // The value before of a group moves only when its sample is kept: a delta counts every event
    // since the sample kept before, whatever the rate of the group.
    for (std::size_t i = 0; i < m_links; ++i)
    {
        std::optional<Link> &slot = m_link.at(i);
        if (!slot.has_value())
        {
            continue;
        }
        Link &link = *slot;
        const datalink::TransportCounters &now = counters.transport.at(i);
        datalink::TransportCounters &before = m_previous.transport.at(i);
        if (link.transport.group.publish(time,
                                         {delta(now.droppedCobs, before.droppedCobs),
                                          delta(now.droppedCrc, before.droppedCrc),
                                          delta(now.droppedOversize, before.droppedOversize),
                                          delta(now.lostBytes, before.lostBytes),
                                          delta(now.lineErrors, before.lineErrors)}))
        {
            before = now;
        }
        const datalink::LinkLayerCounters &layerNow = counters.link.at(i);
        datalink::LinkLayerCounters &layerBefore = m_previous.link.at(i);
        std::uint32_t &queueBefore = m_previous.receivedQueueFull.at(i);
        const std::uint32_t queueNow = counters.receivedQueueFull.at(i);
        if (link.layer.group.publish(
                time,
                {delta(layerNow.failedAfterRetries, layerBefore.failedAfterRetries),
                 delta(layerNow.refusedWindowFull, layerBefore.refusedWindowFull),
                 delta(layerNow.refusedNack, layerBefore.refusedNack),
                 delta(layerNow.duplicates, layerBefore.duplicates),
                 delta(queueNow, queueBefore)}))
        {
            layerBefore = layerNow;
            queueBefore = queueNow;
        }
    }
    if (m_nodeGroup->group.publish(
            time,
            {delta(counters.node.noRoute, m_previous.node.noRoute),
             delta(counters.node.unknownSource, m_previous.node.unknownSource),
             delta(counters.node.malformed, m_previous.node.malformed),
             delta(counters.node.tableFull, m_previous.node.tableFull),
             delta(counters.notTaken, m_previous.notTaken)}))
    {
        m_previous.node = counters.node;
        m_previous.notTaken = counters.notTaken;
    }
    if (m_reliable->group.publish(time, {delta(logs.refusedFull, m_previousLogs.refusedFull)}))
    {
        m_previousLogs = logs;
    }
    if (m_bulk->group.publish(time,
                              {delta(samples.sent, m_previousSamples.sent),
                               delta(samples.resent, m_previousSamples.resent)}))
    {
        m_previousSamples = samples;
    }
}

} // namespace quadrille::telemetry
