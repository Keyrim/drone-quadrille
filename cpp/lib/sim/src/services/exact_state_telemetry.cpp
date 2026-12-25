#include "services/exact_state_telemetry.hpp"

#include "attitude/models/angles.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "sim/models/exact_state.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_os/clock.hpp>

#include <array>
#include <cstdint>

namespace quadrille::sim
{

namespace
{

    /** @brief The rate of the steps, one a sample of the IMU, in Hz */
    constexpr std::uint16_t STEP_HZ = 1000;

    /** @brief The value of a count of an angle, in degrees: as those of attitude */
    constexpr float ANGLE_SCALE = 0.01F;

    /** @brief The value of a count of a rate, in rad/s: as those of attitude */
    constexpr float RATE_SCALE = 0.0011F;

    /** @brief The value of a count of a position, in m: up to 327 m from the origin */
    constexpr float POSITION_SCALE = 0.01F;

    /** @brief The value of a count of a speed, in m/s */
    constexpr float VELOCITY_SCALE = 0.01F;

    // Kept by the groups, not copied: static. The heading, from 0 to under 360, is counted from
    // 180, so that a count holds it.
    constexpr std::array<telemetry::ChannelSpec, 3> ANGLE_CHANNELS{
        {{.name = "roll", .unit = "deg", .scale = ANGLE_SCALE},
         {.name = "pitch", .unit = "deg", .scale = ANGLE_SCALE},
         {.name = "heading", .unit = "deg", .scale = ANGLE_SCALE, .offset = 180.0F}}};
    constexpr std::array<telemetry::ChannelSpec, 3> RATE_CHANNELS{
        {{.name = "x", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "y", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "z", .unit = "rad/s", .scale = RATE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 3> POSITION_CHANNELS{
        {{.name = "x", .unit = "m", .scale = POSITION_SCALE},
         {.name = "y", .unit = "m", .scale = POSITION_SCALE},
         {.name = "z", .unit = "m", .scale = POSITION_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 3> VELOCITY_CHANNELS{
        {{.name = "x", .unit = "m/s", .scale = VELOCITY_SCALE},
         {.name = "y", .unit = "m/s", .scale = VELOCITY_SCALE},
         {.name = "z", .unit = "m/s", .scale = VELOCITY_SCALE}}};

} // namespace

ExactStateTelemetry::ExactStateTelemetry(telemetry::TelemetryNode &parent)
    : m_node(parent.createNode("sim")),
      m_angles(m_node.createGroup("angles", STEP_HZ, ANGLE_CHANNELS)),
      m_rate(m_node.createGroup("rate", STEP_HZ, RATE_CHANNELS)),
      m_position(m_node.createGroup("position", STEP_HZ, POSITION_CHANNELS)),
      m_velocity(m_node.createGroup("velocity", STEP_HZ, VELOCITY_CHANNELS))
{
}

void ExactStateTelemetry::publish(act::os::Clock::time_point time, const ExactState &state)
{
    // The angles are calculated only for a group that is on: a step comes each millisecond.
    if (m_angles.appliedHz() != 0)
    {
        const auto &[w, x, y, z] = state.orientation;
        const attitude::Angles angles = attitude::anglesOf({.w = w, .x = x, .y = y, .z = z});
        m_angles.publish(time, {angles.roll, angles.pitch, angles.heading});
    }
    m_rate.publish(time, state.angularRate);
    m_position.publish(time, state.position);
    m_velocity.publish(time, state.velocity);
}

} // namespace quadrille::sim
