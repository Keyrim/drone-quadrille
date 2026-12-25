#include "attitude/services/attitude_manager.hpp"

#include "attitude/constants/loop_timings.hpp"
#include "attitude/models/angles.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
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
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <utility>
#include <variant>

namespace quadrille::attitude
{

namespace
{

    /** @brief The rate of the turns that tell an attitude, one a sample of the IMU, in Hz */
    constexpr std::uint16_t SAMPLE_HZ = 1000;

    /** @brief The value of a count of an angle, in degrees */
    constexpr float ANGLE_SCALE = 0.01F;

    /** @brief The value of a count of a rate, in rad/s: as that of the gyroscope of imu */
    constexpr float RATE_SCALE = 0.0011F;

    /** @brief The value of a count of a throttle or of a thrust, a share of the most of a motor */
    constexpr float SHARE_SCALE = 0.0001F;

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

    /** @brief Whether the estimation can use a sample: a change of state, and a sample whose read
     *         failed, have no values */
    bool hasValues(const imu::ImuData &data)
    {
        return data.measures.angularRate.has_value() && data.measures.acceleration.has_value();
    }

} // namespace

AttitudeManager::AttitudeManager(time::Clocks clocks,
                                 diag::DiagManager &diag,
                                 telemetry::TelemetryNode &parent,
                                 motor::MotorManager &motor,
                                 AbsAttitudeFilter &filter,
                                 act::ao::AbsActiveObject<AttitudeEvent> &events,
                                 AbsAttitudeListener &listener)
    : m_motor(motor),
      m_events(events),
      m_listener(listener),
      m_estimator(diag, filter, *this),
      m_node(parent.createNode("attitude")),
      m_angles(m_node.createGroup("angles", SAMPLE_HZ, ANGLE_CHANNELS)),
      m_rate(m_node.createGroup("rate", SAMPLE_HZ, RATE_CHANNELS)),
      m_setpointGroup(m_node.createGroup("setpoint", SAMPLE_HZ, SETPOINT_CHANNELS)),
      m_thrustsGroup(m_node.createGroup("thrusts", SAMPLE_HZ, THRUST_CHANNELS)),
      m_backup(clocks.logical, [this](act::timer::Timer::StartId start) {
          // Out of the assertion, whose condition a build without assertions does not
          // evaluate.
          [[maybe_unused]] const bool isAccepted = m_events.postEvent(AttitudeBackup{start});
          ACT_OS_ASSERT(isAccepted && "the queue of attitude holds every event that can wait");
      })
{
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

void AttitudeManager::setSetpoint(const RateSetpoint &setpoint)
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
        // The thrusts of the turn before: control() did not write over them yet.
        m_estimator.onImuData(*deposits.imu, m_thrusts);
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
    const RateSetpoint setpoint = control();
    if (m_told.has_value())
    {
        {
            const std::lock_guard lock(m_section);
            m_lastAttitude = *m_told;
        }
        m_listener.onAttitude(*m_told);
        publish(*m_told, setpoint);
        m_told.reset();
    }
}

RateSetpoint AttitudeManager::control()
{
    // The cut before the setpoint: a turn that sees a release sees the setpoint given before it
    // too, and not the one of the flight before.
    const bool isCut = m_motor.isCut();
    const RateSetpoint setpoint = lastSetpoint();
    const AttitudeState state = m_told.has_value() ? m_told->state : m_lastAttitude.state;
    if (isCut || state != AttitudeState::READY)
    {
        // Held at its start: the first thrusts of a flight owe nothing to the one before.
        m_controller.reset();
        m_thrusts = {};
    }
    else if (m_told.has_value() && m_told->angularRate.has_value())
    {
        m_thrusts = m_controller.update(setpoint, *m_told->angularRate, m_told->time);
    }
    // Else no new rate to control from: the same thrusts again, so that the hold of esc goes on
    // until imu says that it is lost. What fails is logged by esc (CPP-18).
    static_cast<void>(m_motor.apply(m_thrusts));
    return setpoint;
}

void AttitudeManager::publish(const AttitudeData &data, const RateSetpoint &setpoint)
{
    // The angles are calculated only for a group that is on: the loop runs at each sample.
    if (data.orientation.has_value() && m_angles.appliedHz() != 0)
    {
        const Angles angles = anglesOf(*data.orientation);
        m_angles.publish(data.time, {angles.roll, angles.pitch, angles.heading});
    }
    if (data.angularRate.has_value())
    {
        m_rate.publish(data.time, {data.angularRate->x, data.angularRate->y, data.angularRate->z});
    }
    if (data.state == AttitudeState::READY)
    {
        m_setpointGroup.publish(
            data.time,
            {setpoint.rate.x, setpoint.rate.y, setpoint.rate.z, setpoint.throttle});
        m_thrustsGroup.publish(
            data.time,
            {m_thrusts.frontRight, m_thrusts.rearLeft, m_thrusts.frontLeft, m_thrusts.rearRight});
    }
}

AttitudeManager::Deposits AttitudeManager::takeDeposits()
{
    const std::lock_guard lock(m_section);
    return std::exchange(m_deposits, {});
}

RateSetpoint AttitudeManager::lastSetpoint() const
{
    const std::lock_guard lock(m_section);
    return m_setpoint;
}

} // namespace quadrille::attitude
