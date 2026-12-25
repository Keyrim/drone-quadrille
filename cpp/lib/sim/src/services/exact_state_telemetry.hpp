#pragma once

#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

namespace quadrille::sim
{

struct ExactState;

/**
 * @brief The groups of telemetry that carry the exact state of a drone: `angles`, `rate`,
 *        `position` and `velocity`, under the node `sim`
 * @note Made at start-up, before the first configuration is applied, since a group made after is
 *       refused. Published from one task only.
 */
class ExactStateTelemetry final
{
  public:
    /**
     * @brief Constructor: make the groups
     * @param parent The node the node `sim` is made under; must outlive this
     */
    explicit ExactStateTelemetry(telemetry::TelemetryNode &parent);

  public:
    /**
     * @brief Publish the state after a step, in the four groups
     * @param time The time of the step, on the logical clock
     * @param state The state
     */
    void publish(act::os::Clock::time_point time, const ExactState &state);

  private:
    telemetry::TelemetryNode m_node; ///< `sim`; before the groups, which are under it
    telemetry::TelemetryGroup m_angles;
    telemetry::TelemetryGroup m_rate;
    telemetry::TelemetryGroup m_position;
    telemetry::TelemetryGroup m_velocity;
};

} // namespace quadrille::sim
