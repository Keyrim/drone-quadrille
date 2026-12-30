#pragma once

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/bulk_counters.hpp"
#include "datalink/models/datalink_counters.hpp"
#include "datalink/models/reliable_counters.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief The groups of telemetry that carry what datalink dropped, refused or relayed, each
 *        channel a count of the events since the sample before
 *
 * The groups are under the node `datalink`: a node per link, `link0` and on, with the groups
 * `transport` and `layer`; then the groups `node`, `reliable` and `bulk`. Their channels are in
 * datalink_telemetry.cpp. Each has the unit `count` and the scale 1.
 * @note A member of its owner, made at start-up before the first configuration is applied, since
 *       a group made after is refused. Published from one task only.
 */
class DatalinkTelemetry
{
  public:
    /** @brief The rate at which the owner publishes the groups, in Hz */
    static constexpr std::uint16_t NATURAL_HZ = 10;

  public:
    /**
     * @brief Constructor: make the groups
     * @param root The node the node `datalink` is made under; must outlive this
     * @param links The links of the node; at most the links datalink holds
     */
    DatalinkTelemetry(TelemetryNode &root, std::size_t links);

    /** @brief Forget the groups, before the node they are under */
    ~DatalinkTelemetry() = default;

    DatalinkTelemetry(const DatalinkTelemetry &) = delete;
    DatalinkTelemetry(DatalinkTelemetry &&) = delete;
    DatalinkTelemetry &operator=(const DatalinkTelemetry &) = delete;
    DatalinkTelemetry &operator=(DatalinkTelemetry &&) = delete;

  public:
    /**
     * @brief Publish the counters: each channel is its counter minus its value at the sample
     *        kept before, saturated at 32 767; the first sample is the counter since datalink
     *        started
     * @param time The time of the sample, on the logical clock
     * @param counters What datalink counts
     * @param logs What the sender of the logs refused
     * @param samples What the bulk lane of the samples sent
     */
    void publish(act::os::Clock::time_point time,
                 const datalink::DatalinkCounters &counters,
                 const datalink::ReliableCounters &logs,
                 const datalink::BulkCounters &samples);

  private:
    /** @brief A group made in place, since a group is neither copied nor moved */
    struct Made
    {
        /** @brief Constructor: make the group under a node */
        Made(TelemetryNode &parent, const char *name, std::span<const ChannelSpec> channels);

        TelemetryGroup group;
    };

    /** @brief The node of a link, and its groups */
    struct Link
    {
        /** @brief Constructor: make the node under a node, and its groups */
        Link(TelemetryNode &parent, const char *name);

        TelemetryNode node;
        Made transport;
        Made layer;
    };

  private:
    TelemetryNode m_node;
    std::size_t m_links;
    std::array<std::optional<Link>, datalink::MAX_LINKS> m_link;
    std::optional<Made> m_nodeGroup;
    std::optional<Made> m_reliable;
    std::optional<Made> m_bulk;
    datalink::DatalinkCounters m_previous{};
    datalink::ReliableCounters m_previousLogs{};
    datalink::BulkCounters m_previousSamples{};
};

} // namespace quadrille::telemetry
