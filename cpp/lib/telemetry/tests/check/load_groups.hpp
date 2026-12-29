#pragma once

#include "numbered_channels.hpp"

#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadrille::telemetry
{

/**
 * @brief The load the test programs of the drone publish, under the node `load`: wide groups at
 *        each millisecond, a megabyte of counts a second when all are on, each channel a known
 *        function of the time of its sample, loadCount()
 * @note Made at start-up, before the first configuration is applied, which refuses a group made
 *       after; published from one task only; destroyed before the tree of its root.
 */
class LoadGroups
{
  public:
    static constexpr std::size_t GROUPS = 7;    ///< The groups of the load
    static constexpr std::size_t CHANNELS = 71; ///< The channels of each
    static constexpr std::uint16_t HZ = 1000;   ///< Their natural rate: each cycle

    /** @brief The names of the groups, under `load` */
    static constexpr std::array<const char *, GROUPS> NAMES{"a", "b", "c", "d", "e", "f", "g"};

    /** @brief The names of the channels of a group */
    static constexpr auto CHANNEL_NAMES = numberedNames<CHANNELS>();

    /** @brief The channels of each group, half a unit a count */
    static constexpr std::array<ChannelSpec, CHANNELS> CHANNEL_SPECS =
        numberedChannels(CHANNEL_NAMES, 0.5F);

  public:
    /**
     * @brief Constructor: make the node `load` under a node, and the groups under it
     * @param root The root of the tree, for their paths; its tree must outlive the groups
     */
    explicit LoadGroups(TelemetryNode &root);

  public:
    /**
     * @brief Compute the values of the groups that are on, and publish nothing
     * @param time The time of the cycle, a whole millisecond
     */
    void prepare(act::os::Clock::time_point time);

    /** @brief Publish the groups that the last prepare() computed: one turned on since waits for
     *         the next cycle, as it has no value of this one */
    void publishPrepared();

  private:
    TelemetryNode m_node; ///< The node `load`
    std::array<TelemetryGroup, GROUPS> m_groups;
    std::array<std::array<float, CHANNELS>, GROUPS> m_values{};
    std::array<bool, GROUPS> m_isPrepared{}; ///< Whether the last prepare() computed the group
    act::os::Clock::time_point m_time;       ///< The time of the cycle prepared
};

/**
 * @brief Get the count of a channel of a group of the load at a time
 * @param group The index of the group in LoadGroups::NAMES
 * @param channel The index of the channel in the group
 * @param timeUs The logical time of the sample, in microseconds
 * @return The count
 */
[[nodiscard]] constexpr std::int16_t loadCount(std::size_t group,
                                               std::size_t channel,
                                               std::int64_t timeUs)
{
    // Odd steps, so that a count differs from those of its neighbours in time, in channel and in
    // group: a value in the wrong place is seen.
    constexpr std::uint32_t MS_STEP = 7;
    constexpr std::uint32_t CHANNEL_STEP = 257;
    constexpr std::uint32_t GROUP_STEP = 8191;
    constexpr std::int64_t US_PER_MS = 1000;
    const auto ms = static_cast<std::uint32_t>(timeUs / US_PER_MS);
    return static_cast<std::int16_t>(static_cast<std::uint16_t>(
        (ms * MS_STEP) + (static_cast<std::uint32_t>(channel) * CHANNEL_STEP) +
        (static_cast<std::uint32_t>(group) * GROUP_STEP)));
}

} // namespace quadrille::telemetry
