#pragma once

#include "attitude/models/attitude_data.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/types/attitude_event.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_os/critical_section.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::attitude
{

/**
 * @brief The attitude of the drone, and the loop that calculates it: a turn at each sample of the
 *        IMU, or at each BACKUP_PERIOD without one, made by AttitudeEstimator, told to one
 *        listener and published
 * @note The listener of imu, and the handler of an active object it is given. The calls of imu only
 *       deposit their data, the last of each kind, and wake the object; its thread runs the turns,
 *       one at a time, and is the only one that calls the estimator and the listener, and that
 *       publishes.
 * @note Under the node `attitude` of telemetry, the groups `angles` (`roll`, `pitch` and
 *       `heading`, deg, those of anglesOf()) and `rate` (`x`, `y` and `z`, rad/s), 1000 Hz, carry
 *       the attitude told to the listener, at its time, published just after it is told. A state
 *       other than READY publishes nothing.
 */
class AttitudeManager : public act::foundation::AbsManager,
                        public act::ao::AbsActiveObjectHandler<AttitudeEvent>,
                        public imu::AbsImuListener,
                        private AbsAttitudeListener // of its own estimator
{
  public:
    /** @brief The events the object of attitude holds: every one that can wait, the one handled
     *         included, even when the turns last longer than BACKUP_PERIOD. 2 wake-ups of imu, the
     *         one handled and the next; 3 calls of the backup, those of its last three starts; 1
     *         call more, of an older start, where the thread of the timers can be paused between
     *         taking a call and posting it, as on the laptop. A program declares its object with
     *         it */
    static constexpr std::size_t QUEUE_CAPACITY = 2 + 3 + 1;

  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers: the logical clock times the backup; it must outlive the
     *        manager
     * @param diag The logs; must outlive the manager
     * @param parent The node of telemetry the node `attitude` is made under, before the first
     *        configuration of telemetry is applied, else its groups are refused; its tree must
     *        outlive the manager
     * @param events The active object whose handler is the manager, started by the program once
     *        init() succeeded; must outlive the manager
     * @param listener Told the attitude, at the end of a turn; must outlive the manager
     */
    AttitudeManager(time::Clocks clocks,
                    diag::DiagManager &diag,
                    telemetry::TelemetryNode &parent,
                    act::ao::AbsActiveObject<AttitudeEvent> &events,
                    AbsAttitudeListener &listener);

    /** @brief Nothing special */
    ~AttitudeManager() override = default;

  public:
    /**
     * @brief Start the estimator; the loop starts with the object
     * @note Called once, before the object starts.
     * @return What the init() of the estimator returns
     */
    bool init() override;

    /** @brief Start the backup, in the thread of the object: the loop beats even if the IMU never
     *         tells anything */
    void onStart() override;

    /**
     * @brief Make a turn of the loop, in the thread of the object
     * @note A call of the backup started again since is dropped.
     * @param event What woke the loop
     */
    void handle(const AttitudeEvent &event) override;

    /**
     * @brief Deposit a sample, or a change of state, for the next turn, and wake the loop
     * @note From one thread, that of the object of imu. It never waits for the loop: what the loop
     *       did not take yet is written over.
     * @param data The data of imu
     */
    void onImuData(const imu::ImuData &data) override;

    /**
     * @brief Deposit a turn of the compass, for the next turn of the loop
     * @note As onImuData(), but it does not wake the loop: it comes just after the sample of the
     *       same step, which did.
     * @param data The data of the compass
     */
    void onCompassData(const imu::CompassData &data) override;

    /**
     * @brief Get how many samples with values were written over before a turn took them: many say
     *        that the loop is too slow
     * @note From any thread.
     * @return The samples lost since the start
     */
    [[nodiscard]] std::uint32_t overwrittenSamples() const;

    /**
     * @brief Get how many turns the backup made, the IMU silent
     * @note From any thread.
     * @return The turns with neither a sample nor a change of state since the start
     */
    [[nodiscard]] std::uint32_t turnsWithoutSample() const;

    /**
     * @brief Get what the filter learnt of the offset of the gyroscope since its last start
     * @note From the thread of the object of attitude, a call of the listener included.
     * @return The offset, in rad/s, in the axes of the drone
     */
    [[nodiscard]] imu::Vector3 learntOffset() const;

  private:
    /** @brief What imu told since the last turn, the last of each kind */
    struct Deposits
    {
        std::optional<imu::ImuData> imu;         ///< A sample, or a change of state
        std::optional<imu::CompassData> compass; ///< A turn of the compass
    };

    /**
     * @brief From the estimator, during a turn: keep the attitude, told to the listener at the end
     *        of the turn
     * @param data The attitude
     */
    void onAttitude(const AttitudeData &data) override;

    /**
     * @brief Make the turn that a deposit of imu asks for; the next deposit posts a wake-up from
     *        now on
     * @param deposit The wake-up
     */
    void take(const AttitudeImuDeposit &deposit);

    /**
     * @brief Make the turn of the backup, unless its timer was started again since
     * @param backup The call of the timer, with the number of its start
     */
    void take(const AttitudeBackup &backup);

    /**
     * @brief Make a turn: give the estimator what is new, then tell the listener, then publish
     * @param isBackup Whether the backup asks for it: then counted when the IMU told nothing
     */
    void turn(bool isBackup);

    /**
     * @brief Publish the angles and the rate of an attitude, those it has
     * @param data The attitude
     */
    void publish(const AttitudeData &data);

    /** @return The deposits since the last call, which are not given again */
    [[nodiscard]] Deposits takeDeposits();

  private:
    act::ao::AbsActiveObject<AttitudeEvent> &m_events;
    AbsAttitudeListener &m_listener;
    AttitudeEstimator m_estimator;
    /** @brief What the estimator told in the turn that runs, if anything */
    std::optional<AttitudeData> m_told;

    telemetry::TelemetryNode m_node;    ///< `attitude`, above the groups
    telemetry::TelemetryGroup m_angles; ///< The orientation, as angles
    telemetry::TelemetryGroup m_rate;   ///< The angular rate

    /** @brief Held to write or take the deposits, for a copy only */
    act::os::CriticalSection m_section;
    Deposits m_deposits;
    /** @brief Whether a wake-up of imu waits in the queue: set by the call of imu, cleared when it
     *         is handled or refused */
    std::atomic<bool> m_wakeUpWaits{false};

    std::atomic<std::uint32_t> m_overwrittenSamples{0};
    std::atomic<std::uint32_t> m_turnsWithoutSample{0};

    // The timer last: destroyed first, waiting for its call in progress, before what the call uses.
    act::timer::Timer m_backup; ///< BACKUP_PERIOD, on the logical clock
};

} // namespace quadrille::attitude
