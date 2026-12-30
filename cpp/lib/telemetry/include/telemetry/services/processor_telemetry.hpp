#pragma once

#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::telemetry
{

/**
 * @brief The group of telemetry `processor`: the share of the processor that each task took since
 *        the sample before, in percent, a channel per task
 * @note It reads no clock and no kernel: the program gives it the counters. A member of its owner,
 *       made at start-up before the first configuration is applied, since a group made after is
 *       refused. Published from one task only.
 */
class ProcessorTelemetry
{
  public:
    static constexpr std::uint16_t NATURAL_HZ =
        10;                                      ///< The rate at which the owner publishes, in Hz
    static constexpr std::size_t MAX_TASKS = 12; ///< The most tasks followed

  public:
    /**
     * @brief Constructor: make the group
     * @param root The node the group is made under; its tree must outlive this
     * @param tasks The name of each task, a string literal that a channel may have; those past
     *        MAX_TASKS are not followed
     */
    ProcessorTelemetry(TelemetryNode &root, std::span<const char *const> tasks);

    /** @brief Forget the group, before the node it is under */
    ~ProcessorTelemetry() = default;

    ProcessorTelemetry(const ProcessorTelemetry &) = delete;
    ProcessorTelemetry(ProcessorTelemetry &&) = delete;
    ProcessorTelemetry &operator=(const ProcessorTelemetry &) = delete;
    ProcessorTelemetry &operator=(ProcessorTelemetry &&) = delete;

  public:
    /**
     * @brief Publish the shares since the sample kept before, or since the last call while the
     *        group is off; the first call publishes nothing
     * @note The counters may wrap, once at most between two calls that move them: at the rates of
     *       the group, 1 Hz at least, a counter of the cycles of a processor under 4 GHz does not.
     * @param time The time of the sample, on the logical clock
     * @param now The counter that the times of the tasks are measured on
     * @param runTimes How long each task has run, on that counter, in the order of the names
     */
    void publish(act::os::Clock::time_point time,
                 std::uint32_t now,
                 std::span<const std::uint32_t> runTimes);

  private:
    /** @brief Keep the counters, for the next shares */
    void keep(std::uint32_t now, std::span<const std::uint32_t> runTimes);

  private:
    std::size_t m_tasks; ///< Those followed
    std::array<ChannelSpec, MAX_TASKS> m_channels;
    TelemetryGroup m_group; ///< After its channels, which it keeps
    bool m_hasPrevious{false};
    std::uint32_t m_previousNow{0};
    std::array<std::uint32_t, MAX_TASKS> m_previous{};
};

} // namespace quadrille::telemetry
