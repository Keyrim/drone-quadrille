#include "attitude/services/attitude_manager.hpp"

#include "attitude/constants/loop_timings.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_timer/timer.hpp>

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

    /** @brief Whether the estimation can use a sample: a change of state, and a sample whose read
     *         failed, have no values */
    bool hasValues(const imu::ImuData &data)
    {
        return data.measures.angularRate.has_value() && data.measures.acceleration.has_value();
    }

} // namespace

AttitudeManager::AttitudeManager(time::Clocks clocks,
                                 diag::DiagManager &diag,
                                 act::ao::AbsActiveObject<AttitudeEvent> &events,
                                 AbsAttitudeListener &listener)
    : m_events(events),
      m_listener(listener),
      m_estimator(diag, *this),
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
    return m_estimator.init();
}

void AttitudeManager::onStart()
{
    m_backup.startOnce(BACKUP_PERIOD);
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
        m_estimator.onImuData(*deposits.imu);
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
    if (m_told.has_value())
    {
        m_listener.onAttitude(*m_told);
        m_told.reset();
    }
}

AttitudeManager::Deposits AttitudeManager::takeDeposits()
{
    const std::lock_guard lock(m_section);
    return std::exchange(m_deposits, {});
}

} // namespace quadrille::attitude
