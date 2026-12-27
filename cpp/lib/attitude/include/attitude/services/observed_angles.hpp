#pragma once

#include "attitude/models/quaternion.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

namespace quadrille::attitude
{

/**
 * @brief The angles of a filter that is observed, published beside those of the one that flies: the
 *        node `observed`, and its group `angles`, whose channels are those of `attitude.angles`
 */
class ObservedAngles
{
  public:
    /**
     * @brief Constructor
     * @param parent The node `attitude`, before the first configuration of telemetry is applied;
     * its tree must outlive this
     */
    explicit ObservedAngles(telemetry::TelemetryNode &parent);

  public:
    /**
     * @brief Publish an orientation
     * @param time The time of its sample, logical
     * @param orientation The orientation, whose numbers are finite
     */
    void publish(act::os::Clock::time_point time, const Quaternion &orientation);

  private:
    telemetry::TelemetryNode m_node;    ///< `observed`, above the group
    telemetry::TelemetryGroup m_angles; ///< The orientation, as angles
};

} // namespace quadrille::attitude
