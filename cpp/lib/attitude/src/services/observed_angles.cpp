#include "attitude/services/observed_angles.hpp"

#include "attitude/constants/angle_channels.hpp"
#include "attitude/constants/loop_timings.hpp"
#include "attitude/models/angles.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

namespace quadrille::attitude
{

ObservedAngles::ObservedAngles(telemetry::TelemetryNode &parent)
    : m_node(parent.createNode("observed")),
      m_angles(m_node.createGroup("angles", SAMPLE_HZ, ANGLE_CHANNELS))
{
}

void ObservedAngles::publish(act::os::Clock::time_point time, const Quaternion &orientation)
{
    // The angles are calculated only for a group that is on: the loop runs at each sample.
    if (m_angles.appliedHz() == 0)
    {
        return;
    }
    const Angles angles = anglesOf(orientation);
    m_angles.publish(time, {angles.roll, angles.pitch, angles.heading});
}

} // namespace quadrille::attitude
