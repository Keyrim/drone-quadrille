#pragma once

#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/link_layer_counters.hpp"
#include "datalink/models/node_layer_counters.hpp"
#include "datalink/models/transport_counters.hpp"

#include <act_os/clock.hpp>

#include <cstddef>
#include <cstdint>
#include <string_view>

// What the nodes of the speed test log of the counters of their manager, one fact per line, so
// that the ends and the relay read the same.

namespace quadrille::datalink::speed
{

/**
 * @brief Log the counters of a link of a manager, one per line: of its transport, of the queue of
 *        the thread for its blocks, and of its link layer
 * @tparam TLine A callable that logs one line of the parts it is given, each written as the log
 *               writes it
 * @param counters The counters of the manager
 * @param link The index of the link, below MAX_LINKS
 * @param prefix Written at the start of each line: which link, for a node of several
 * @param line Logs a line
 */
template <class TLine>
void reportLinkCounters(const DatalinkCounters &counters,
                        std::size_t link,
                        std::string_view prefix,
                        TLine line)
{
    const TransportCounters &transport = counters.transport.at(link);
    line(prefix, "transport: droppedCobs ", transport.droppedCobs);
    line(prefix, "transport: droppedCrc ", transport.droppedCrc);
    line(prefix, "transport: droppedOversize ", transport.droppedOversize);
    line(prefix, "transport: lostBytes ", transport.lostBytes);
    line(prefix, "transport: lineErrors ", transport.lineErrors);
    line(prefix, "transport: droppedMalformed ", transport.droppedMalformed);
    line(prefix, "manager: receivedQueueFull ", counters.receivedQueueFull.at(link));
    const LinkLayerCounters &layer = counters.link.at(link);
    line(prefix, "link layer: failedAfterRetries ", layer.failedAfterRetries);
    line(prefix, "link layer: refusedWindowFull ", layer.refusedWindowFull);
    line(prefix, "link layer: refusedNack ", layer.refusedNack);
    line(prefix, "link layer: duplicates ", layer.duplicates);
    line(prefix, "link layer: incompatible ", layer.incompatible);
    line(prefix, "link layer: malformed ", layer.malformed);
    line(prefix, "link layer: neighboursFull ", layer.neighboursFull);
    line(prefix, "link layer: secondAddress ", layer.secondAddress);
    line(prefix, "link layer: transportRefused ", layer.transportRefused);
    const RoundTrips &trips = layer.roundTrips;
    const auto micros = [](act::os::Clock::duration duration) {
        return static_cast<std::uint32_t>(duration.count());
    };
    line(prefix, "link layer: roundTrips ", trips.count);
    line(prefix,
         "link layer: roundTripMeanUs ",
         trips.count == 0 ? 0U : micros(trips.total / trips.count));
    line(prefix, "link layer: roundTripShortestUs ", micros(trips.shortest));
    line(prefix, "link layer: roundTripLongestUs ", micros(trips.longest));
}

/**
 * @brief Log the counters of the node layer of a manager, and its messages not taken, one per line
 * @tparam TLine A callable that logs one line of the parts it is given, each written as the log
 *               writes it
 * @param counters The counters of the manager
 * @param line Logs a line
 */
template <class TLine>
void reportNodeCounters(const DatalinkCounters &counters, TLine line)
{
    const NodeLayerCounters &node = counters.node;
    line("node layer: noRoute ", node.noRoute);
    line("node layer: unknownSource ", node.unknownSource);
    line("node layer: malformed ", node.malformed);
    line("node layer: noNodeOfType ", node.noNodeOfType);
    line("node layer: linkRefused ", node.linkRefused);
    line("node layer: tableFull ", node.tableFull);
    line("node layer: relayed ", node.relayed);
    line("manager: notTaken ", counters.notTaken);
}

} // namespace quadrille::datalink::speed
