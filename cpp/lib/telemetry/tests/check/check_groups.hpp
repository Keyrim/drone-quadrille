#pragma once

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace quadrille::telemetry
{

/**
 * @brief The groups the test programs of the drone publish, under the node `check`: each channel
 *        is a known function of the time of its sample, expectedCount(), so that the ground
 *        computes what it expects from the time of a row
 * @note A cycle is a millisecond: check.fast is published at each cycle, check.wide at each
 *       FAST_HZ / WIDE_HZ, check.slow at each FAST_HZ / SLOW_HZ, all with the time of the cycle.
 *       Made at start-up, before the first configuration is applied, which refuses a group made
 *       after; published from one task only; destroyed before the tree of its root.
 */
class CheckGroups
{
  public:
    static constexpr std::uint16_t FAST_HZ = 1000; ///< The natural rate of check.fast: each cycle
    static constexpr std::uint16_t WIDE_HZ = 250;  ///< The natural rate of check.wide
    static constexpr std::uint16_t SLOW_HZ = 50;   ///< The natural rate of check.slow

    static constexpr std::string_view FAST_PATH = "check.fast"; ///< The path of check.fast
    static constexpr std::string_view WIDE_PATH = "check.wide"; ///< The path of check.wide
    static constexpr std::string_view SLOW_PATH = "check.slow"; ///< The path of check.slow

    /** @brief The channels of check.fast: three, a hundredth of a unit a count */
    static constexpr std::array<ChannelSpec, 3> FAST_CHANNELS{{
        {.name = "x", .unit = "", .scale = 0.01F},
        {.name = "y", .unit = "", .scale = 0.01F},
        {.name = "z", .unit = "", .scale = 0.01F},
    }};

    /** @brief The channels of check.wide: as many as a group holds, half a unit a count */
    static constexpr std::array<ChannelSpec, MAX_CHANNELS> WIDE_CHANNELS{{
        {.name = "a", .unit = "", .scale = 0.5F},
        {.name = "b", .unit = "", .scale = 0.5F},
        {.name = "c", .unit = "", .scale = 0.5F},
        {.name = "d", .unit = "", .scale = 0.5F},
        {.name = "e", .unit = "", .scale = 0.5F},
    }};

    /** @brief The channels of check.slow: two, a unit a count */
    static constexpr std::array<ChannelSpec, 2> SLOW_CHANNELS{{
        {.name = "p", .unit = "", .scale = 1.0F},
        {.name = "q", .unit = "", .scale = 1.0F},
    }};

  public:
    /**
     * @brief Constructor: make the node `check` under a node, and the three groups under it
     * @param root The node the groups are made under: the root of the tree, for their paths;
     *             its tree must outlive the groups
     */
    explicit CheckGroups(TelemetryNode &root);

  public:
    /**
     * @brief Publish the groups of a cycle, with the time of the cycle, not of the clock
     * @param origin The time of the cycle 0: the logical time at the start of the publishing,
     *               rounded down to a whole second, so that the periods of the rates fall on
     *               whole milliseconds
     * @param cycle The cycle, at `origin` plus as many milliseconds
     */
    void publish(time::TimePoint<time::LogicalClock> origin, std::uint32_t cycle);

    /**
     * @brief Compute the values of the groups of a cycle, and publish nothing
     * @param origin As in publish()
     * @param cycle As in publish()
     */
    void prepare(time::TimePoint<time::LogicalClock> origin, std::uint32_t cycle);

    /**
     * @brief Publish the groups of the cycle last prepared: only the calls of
     *        TelemetryGroup::publish(), without the computation of the values
     */
    void publishPrepared();

  private:
    TelemetryNode m_node;                                   ///< The node `check`
    TelemetryGroup m_fast;                                  ///< check.fast
    TelemetryGroup m_wide;                                  ///< check.wide
    TelemetryGroup m_slow;                                  ///< check.slow
    time::TimePoint<time::LogicalClock> m_time;             ///< The time of the cycle prepared
    std::array<float, FAST_CHANNELS.size()> m_fastValues{}; ///< The values of check.fast
    std::array<float, WIDE_CHANNELS.size()> m_wideValues{}; ///< The values of check.wide
    std::array<float, SLOW_CHANNELS.size()> m_slowValues{}; ///< The values of check.slow
    bool m_wideDue{false}; ///< check.wide is published in the cycle prepared
    bool m_slowDue{false}; ///< check.slow is published in the cycle prepared
};

/**
 * @brief Get the count of a channel of a group of the check at a time: a sawtooth over the whole
 *        range of std::int16_t, from its minimum to its maximum each second, each channel of each
 *        group shifted along it
 * @param group The path of the group: CheckGroups::FAST_PATH, WIDE_PATH or SLOW_PATH
 * @param channel The index of the channel in the group
 * @param timeUs The logical time of the sample, in microseconds; any, negative included
 * @return The count; 0 for a path that is not a group of the check
 */
[[nodiscard]] std::int16_t expectedCount(std::string_view group,
                                         std::size_t channel,
                                         std::int64_t timeUs);

} // namespace quadrille::telemetry
