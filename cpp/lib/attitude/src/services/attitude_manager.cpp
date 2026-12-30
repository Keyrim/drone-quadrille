#include "attitude/services/attitude_manager.hpp"

#include "attitude/constants/angle_channels.hpp"
#include "attitude/constants/control_settings.hpp"
#include "attitude/constants/loop_timings.hpp"
#include "attitude/models/angle_setpoint.hpp"
#include "attitude/models/angles.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/models/control_terms.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/models/setpoint.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "attitude/utilities/rates_towards.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "motor/services/motor_manager.hpp"
#include "telemetry/models/channel_spec.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_os/clock.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <numbers>
#include <optional>
#include <ratio>
#include <utility>
#include <variant>

namespace quadrille::attitude
{

namespace
{

    /** @brief The value of a count of a rate, in rad/s: as that of the gyroscope of imu */
    constexpr float RATE_SCALE = 0.0011F;

    /** @brief The value of a count of a throttle or of a thrust, a share of the most of a motor */
    constexpr float SHARE_SCALE = 0.0001F;

    /** @brief The value of a count of a number of the quaternion, from -1 to 1 */
    constexpr float QUATERNION_SCALE = 0.00005F;

    /** @brief The value of a count of the offset learnt, in rad/s: it is a small one, MOST_OFFSET
     * at the most */
    constexpr float OFFSET_SCALE = 0.00001F;

    /** @brief The value of a count of the integral and of the derivative, shares of the most of a
     *         motor: smaller than the proportional, and read closer */
    constexpr float FINE_SHARE_SCALE = 0.00002F;

    constexpr float DEGREES_PER_RADIAN = 180.0F / std::numbers::pi_v<float>;

    // Kept by the groups, not copied: static.
    constexpr std::array<telemetry::ChannelSpec, 3> RATE_CHANNELS{
        {{.name = "x", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "y", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "z", .unit = "rad/s", .scale = RATE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 4> SETPOINT_CHANNELS{
        {{.name = "x", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "y", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "z", .unit = "rad/s", .scale = RATE_SCALE},
         {.name = "throttle", .unit = "", .scale = SHARE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 4> THRUST_CHANNELS{
        {{.name = "front_right", .unit = "", .scale = SHARE_SCALE},
         {.name = "rear_left", .unit = "", .scale = SHARE_SCALE},
         {.name = "front_left", .unit = "", .scale = SHARE_SCALE},
         {.name = "rear_right", .unit = "", .scale = SHARE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 4> ORIENTATION_CHANNELS{
        {{.name = "w", .unit = "", .scale = QUATERNION_SCALE},
         {.name = "x", .unit = "", .scale = QUATERNION_SCALE},
         {.name = "y", .unit = "", .scale = QUATERNION_SCALE},
         {.name = "z", .unit = "", .scale = QUATERNION_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 3> OFFSET_CHANNELS{
        {{.name = "x", .unit = "rad/s", .scale = OFFSET_SCALE},
         {.name = "y", .unit = "rad/s", .scale = OFFSET_SCALE},
         {.name = "z", .unit = "rad/s", .scale = OFFSET_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 9> CONTROL_CHANNELS{
        {{.name = "p_x", .unit = "", .scale = SHARE_SCALE},
         {.name = "p_y", .unit = "", .scale = SHARE_SCALE},
         {.name = "p_z", .unit = "", .scale = SHARE_SCALE},
         {.name = "i_x", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "i_y", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "i_z", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "d_x", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "d_y", .unit = "", .scale = FINE_SHARE_SCALE},
         {.name = "d_z", .unit = "", .scale = FINE_SHARE_SCALE}}};
    constexpr std::array<telemetry::ChannelSpec, 2> LOOP_CHANNELS{
        {{.name = "period", .unit = "us", .scale = 1.0F},
         {.name = "latency", .unit = "us", .scale = 1.0F}}};

    /** @brief Whether the estimation can use a sample: a change of state, and a sample whose read
     *         failed, have no values */
    bool hasValues(const imu::ImuData &data)
    {
        return data.measures.angularRate.has_value() && data.measures.acceleration.has_value();
    }

    /** @brief A span in microseconds, as a channel takes it */
    float microsecondsOf(act::os::Clock::duration span)
    {
        return std::chrono::duration<float, std::micro>(span).count();
    }

} // namespace

AttitudeManager::AttitudeManager(time::Clocks clocks,
                                 diag::DiagManager &diag,
                                 telemetry::TelemetryNode &parent,
                                 motor::MotorManager &motor,
                                 AbsAttitudeFilter &filter,
                                 act::ao::AbsActiveObject<AttitudeEvent> &events,
                                 AbsAttitudeListener &listener,
                                 AbsAttitudeFilter *observed)
    : m_logical(clocks.logical),
      m_motor(motor),
      m_events(events),
      m_listener(listener),
      m_estimator(diag, filter, *this, observed),
      m_controller(motor.spin()),
      m_node(parent.createNode("attitude")),
      m_angles(m_node.createGroup("angles", SAMPLE_HZ, ANGLE_CHANNELS)),
      m_rate(m_node.createGroup("rate", SAMPLE_HZ, RATE_CHANNELS)),
      m_setpointGroup(m_node.createGroup("setpoint", SAMPLE_HZ, SETPOINT_CHANNELS)),
      m_thrustsGroup(m_node.createGroup("thrusts", SAMPLE_HZ, THRUST_CHANNELS)),
      m_wanted(m_node.createNode("wanted")),
      m_wantedAngles(m_wanted.createGroup("angles", SAMPLE_HZ, LEAN_CHANNELS)),
      m_orientation(m_node.createGroup("orientation", SAMPLE_HZ, ORIENTATION_CHANNELS)),
      m_offset(m_node.createGroup("offset", SAMPLE_HZ, OFFSET_CHANNELS)),
      m_control(m_node.createGroup("control", SAMPLE_HZ, CONTROL_CHANNELS)),
      m_loop(m_node.createGroup("loop", SAMPLE_HZ, LOOP_CHANNELS)),
      m_backup(clocks.logical, [this](act::timer::Timer::StartId start) {
          // Out of the assertion, whose condition a build without assertions does not
          // evaluate.
          [[maybe_unused]] const bool isAccepted = m_events.postEvent(AttitudeBackup{start});
          ACT_OS_ASSERT(isAccepted && "the queue of attitude holds every event that can wait");
      })
{
    // After the other groups, whose columns then stay in their places.
    if (observed != nullptr)
    {
        m_observed.emplace(m_node);
    }
}

bool AttitudeManager::init()
{
    return m_estimator.init() && m_controller.init();
}

void AttitudeManager::handle(const AttitudeEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

void AttitudeManager::onImuData(const imu::ImuData &data)
{
    bool isSampleLost = false;
    {
        const std::lock_guard lock(m_section);
        isSampleLost = m_deposits.imu.has_value() && hasValues(*m_deposits.imu);
        m_deposits.imu = data;
    }
    if (isSampleLost)
    {
        m_overwrittenSamples.fetch_add(1, std::memory_order_relaxed);
    }
    // A wake-up: one at most waits, and its turn takes the last deposit.
    if (m_wakeUpWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(AttitudeImuDeposit{}))
    {
        // Refused, and counted by the object: the next deposit posts, so that the loop does not
        // stall.
        m_wakeUpWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void AttitudeManager::onCompassData(const imu::CompassData &data)
{
    const std::lock_guard lock(m_section);
    m_deposits.compass = data;
}

void AttitudeManager::setSetpoint(const Setpoint &setpoint)
{
    const std::lock_guard lock(m_section);
    m_setpoint = setpoint;
}

AttitudeData AttitudeManager::lastAttitude() const
{
    const std::lock_guard lock(m_section);
    return m_lastAttitude;
}

std::uint32_t AttitudeManager::overwrittenSamples() const
{
    return m_overwrittenSamples.load(std::memory_order_relaxed);
}

std::uint32_t AttitudeManager::turnsWithoutSample() const
{
    return m_turnsWithoutSample.load(std::memory_order_relaxed);
}

imu::Vector3 AttitudeManager::learntOffset() const
{
    return m_estimator.learntOffset();
}

void AttitudeManager::onAttitude(const AttitudeData &data)
{
    // One place is enough: in a turn, the estimator tells one attitude at most. It is given one
    // sample, and a start, which needs START_SAMPLES of them, never ends in the turn of the change
    // of state that began it.
    m_told = data;
}

void AttitudeManager::take(const AttitudeImuDeposit & /*deposit*/)
{
    // Cleared first: a deposit from now on posts, and gets a turn of its own.
    m_wakeUpWaits.exchange(false, std::memory_order_acq_rel);
    turn(false);
}

void AttitudeManager::take(const AttitudeBackup &backup)
{
    // A call that a pass had taken when a turn started the backup again.
    if (m_backup.isCurrent(backup.start))
    {
        turn(true);
    }
}

void AttitudeManager::turn(bool isBackup)
{
    const Deposits deposits = takeDeposits();
    if (deposits.imu.has_value())
    {
        m_backup.startOnce(BACKUP_PERIOD);
        // The thrusts and the take-off of the turn before: control() did not write over them yet.
        m_estimator.onImuData(*deposits.imu, m_thrusts, m_controller.hasTakenOff());
    }
    else if (isBackup)
    {
        m_turnsWithoutSample.fetch_add(1, std::memory_order_relaxed);
        m_backup.startOnce(BACKUP_PERIOD);
    }
    // After the sample: the compass was read in its step, or in one before.
    if (deposits.compass.has_value())
    {
        m_estimator.onCompassData(*deposits.compass);
    }
    const Asked asked = control();
    if (m_told.has_value())
    {
        // Read just after the thrusts, and only for a group that is on: the loop runs at each
        // sample. A measure, not a timeout.
        if (m_loop.appliedHz() != 0)
        {
            m_latency = m_logical.now() - m_told->time;
        }
        {
            const std::lock_guard lock(m_section);
            m_lastAttitude = *m_told;
        }
        m_listener.onAttitude(*m_told);
        publish(*m_told, asked);
        m_told.reset();
    }
}

AttitudeManager::Asked AttitudeManager::control()
{
    // The cut before the setpoint: a turn that sees a release sees the setpoint given before it
    // too, and not the one of the flight before.
    const bool isCut = m_motor.isCut();
    const Setpoint setpoint = lastSetpoint();
    const AttitudeState state = m_told.has_value() ? m_told->state : m_lastAttitude.state;
    const bool isStopped = isCut || state != AttitudeState::READY;
    if (isStopped)
    {
        // Held at its start: the first thrusts of a flight owe nothing to the one before.
        m_controller.reset();
        m_thrusts = {};
    }
    // After the reset: a drone whose motors are stopped has not taken off.
    const RateSetpoint rates = ratesOf(setpoint);
    if (!isStopped && m_told.has_value() && m_told->angularRate.has_value())
    {
        // Landed, the throttle down, the drone cannot turn to the angles asked: the integral would
        // speed its motors up until they are cut.
        const bool mayBeLanded =
            std::holds_alternative<AngleSetpoint>(setpoint) && rates.throttle <= TAKE_OFF_THROTTLE;
        m_thrusts = m_controller.update(rates, *m_told->angularRate, m_told->time, mayBeLanded);
    }
    // Else no new rate to control from: the same thrusts again, so that the hold of esc goes on
    // until imu says that it is lost. What fails is logged by esc (CPP-18).
    static_cast<void>(m_motor.apply(m_thrusts));
    return {.setpoint = setpoint, .rates = rates};
}

RateSetpoint AttitudeManager::ratesOf(const Setpoint &setpoint) const
{
    if (const auto *const rates = std::get_if<RateSetpoint>(&setpoint))
    {
        return *rates;
    }
    const auto *const angles = std::get_if<AngleSetpoint>(&setpoint);
    if (angles == nullptr || !m_told.has_value() || !m_told->orientation.has_value() ||
        !m_told->angularRate.has_value())
    {
        return {};
    }
    return ratesTowards(*angles,
                        *m_told->orientation,
                        *m_told->angularRate,
                        m_controller.hasTakenOff());
}

void AttitudeManager::publish(const AttitudeData &data, const Asked &asked)
{
    // The angles are calculated only for a group that is on: the loop runs at each sample.
    if (data.orientation.has_value() && m_angles.appliedHz() != 0)
    {
        const Angles angles = anglesOf(*data.orientation);
        m_angles.publish(data.time, {angles.roll, angles.pitch, angles.heading});
    }
    const std::optional<Quaternion> observed = m_estimator.observedOrientation();
    if (m_observed.has_value() && observed.has_value())
    {
        m_observed->publish(data.time, *observed);
    }
    if (data.angularRate.has_value())
    {
        m_rate.publish(data.time, {data.angularRate->x, data.angularRate->y, data.angularRate->z});
    }
    if (data.state == AttitudeState::READY)
    {
        const RateSetpoint &rates = asked.rates;
        m_setpointGroup.publish(data.time,
                                {rates.rate.x, rates.rate.y, rates.rate.z, rates.throttle});
        m_thrustsGroup.publish(
            data.time,
            {m_thrusts.frontRight, m_thrusts.rearLeft, m_thrusts.frontLeft, m_thrusts.rearRight});
        if (const auto *const angles = std::get_if<AngleSetpoint>(&asked.setpoint))
        {
            // Around Y, the nose goes down; a pitch counts it up, as in anglesOf().
            m_wantedAngles.publish(
                data.time,
                {angles->aroundX * DEGREES_PER_RADIAN, -angles->aroundY * DEGREES_PER_RADIAN});
        }
    }
    publishInside(data);
}

void AttitudeManager::publishInside(const AttitudeData &data)
{
    if (data.state != AttitudeState::READY || !data.orientation.has_value())
    {
        m_lastPublished.reset();
        return;
    }
    const Quaternion &orientation = *data.orientation;
    m_orientation.publish(data.time, {orientation.w, orientation.x, orientation.y, orientation.z});
    const imu::Vector3 offset = m_estimator.learntOffset();
    m_offset.publish(data.time, {offset.x, offset.y, offset.z});
    const ControlTerms &terms = m_controller.terms();
    m_control.publish(data.time,
                      {terms.proportional.x,
                       terms.proportional.y,
                       terms.proportional.z,
                       terms.integral.x,
                       terms.integral.y,
                       terms.integral.z,
                       terms.derivative.x,
                       terms.derivative.y,
                       terms.derivative.z});
    if (m_lastPublished.has_value())
    {
        m_loop.publish(data.time,
                       {microsecondsOf(data.time - *m_lastPublished), microsecondsOf(m_latency)});
    }
    m_lastPublished = data.time;
}

AttitudeManager::Deposits AttitudeManager::takeDeposits()
{
    const std::lock_guard lock(m_section);
    return std::exchange(m_deposits, {});
}

Setpoint AttitudeManager::lastSetpoint() const
{
    const std::lock_guard lock(m_section);
    return m_setpoint;
}

} // namespace quadrille::attitude
