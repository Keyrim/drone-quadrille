#pragma once

#include "telemetry/constants/telemetry_constants.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/sample_gate.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <atomic>
#include <cstdint>
#include <initializer_list>
#include <span>

namespace quadrille::telemetry
{

class TelemetryTree;

/**
 * @brief A group of signals published together at one rate: its channels, and the node that
 *        names it
 * @note A member of its owner, made by TelemetryNode::createGroup(), neither copied nor moved.
 *       Publishing is from one task only. It must be destroyed before its tree.
 */
class TelemetryGroup
{
  public:
    /** @brief Forget the group: the tree finds it no more */
    ~TelemetryGroup();

    TelemetryGroup(const TelemetryGroup &) = delete;
    TelemetryGroup(TelemetryGroup &&) = delete;
    TelemetryGroup &operator=(const TelemetryGroup &) = delete;
    TelemetryGroup &operator=(TelemetryGroup &&) = delete;

  public:
    /**
     * @brief Publish a sample: keep or drop it by the rate of the group, turn the values into
     *        counts, and push it to the sink
     * @param time The time of the sample
     * @param values One value per channel; a wrong count drops the sample and counts it lost
     * @return True when the sample passed the gate of the rate, queued or counted lost; false when
     *         the group is off, refused at its creation, or the gate dropped the sample. Not a
     *         failure: a caller may ignore it.
     */
    bool publish(time::TimePoint<time::LogicalClock> time, std::span<const float> values);

    /** @copydoc publish(time::TimePoint<time::LogicalClock>, std::span<const float>) */
    bool publish(time::TimePoint<time::LogicalClock> time, std::initializer_list<float> values);

    /**
     * @brief Test if the group was made
     * @return False if it was refused at its creation
     */
    [[nodiscard]] bool isValid() const;

    /**
     * @brief Get the index of the group in the tree
     * @return The index, under groupCount() of the tree; 0 for a refused group
     */
    [[nodiscard]] std::uint8_t index() const;

    /**
     * @brief Get the rate at which the component publishes the group
     * @return The rate, in Hz
     */
    [[nodiscard]] std::uint16_t naturalHz() const;

    /**
     * @brief Get the rate the configuration gives the group
     * @return The rate, in Hz, at most the natural rate; 0 until a configuration is applied
     */
    [[nodiscard]] std::uint16_t appliedHz() const;

    /**
     * @brief Get the channels of the group
     * @return The channels, as declared
     */
    [[nodiscard]] std::span<const ChannelSpec> channels() const;

    /**
     * @brief Get the node of the group
     * @return The node, which holds its name and its path
     */
    [[nodiscard]] const TelemetryNode &node() const;

  private:
    friend class TelemetryNode;
    friend class TelemetryTree;

    /**
     * @brief Constructor: check the group, and add it to the tree if it holds
     * @param parent The node the group is made under
     * @param name The name of the group
     * @param naturalHz The natural rate
     * @param channels The channels
     */
    TelemetryGroup(TelemetryNode &parent,
                   const char *name,
                   std::uint16_t naturalHz,
                   std::span<const ChannelSpec> channels);

    /**
     * @brief Set the rate the configuration gives the group
     * @param hz The rate, at most the natural rate
     */
    void setAppliedHz(std::uint16_t hz);

    /**
     * @brief Keep or drop a sample by the rate, and push it
     * @param time The time of the sample
     * @param values One value per channel
     * @return True when the sample passed the gate
     * @note The lock of the driver is held by the caller.
     */
    bool publishLocked(time::TimePoint<time::LogicalClock> time, std::span<const float> values);

    /**
     * @brief Find why the group is refused, and log it
     * @return True if it holds
     */
    [[nodiscard]] bool check() const;

  private:
    TelemetryNode m_node;
    std::uint16_t m_naturalHz;
    std::span<const ChannelSpec> m_channels;
    TelemetryTree &m_tree;
    bool m_valid{false};
    std::uint8_t m_index{0};
    std::atomic<std::uint16_t> m_appliedHz{0};
    SampleGate m_gate;
};

} // namespace quadrille::telemetry
