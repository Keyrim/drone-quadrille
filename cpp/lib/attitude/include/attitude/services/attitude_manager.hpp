#pragma once

#include "attitude/constants/loop_timings.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/models/rate_setpoint.hpp"
#include "attitude/models/setpoint.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/services/observed_angles.hpp"
#include "attitude/services/rate_controller.hpp"
#include "attitude/types/attitude_event.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>
#include <act_os/critical_section.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::motor
{
class MotorManager;
} // namespace quadrille::motor

namespace quadrille::attitude
{

class AbsAttitudeFilter;

/**
 * @brief The attitude of the drone, and the loop that calculates it and controls the drone: a turn
 *        at each sample of the IMU, or at each BACKUP_PERIOD without one. In a turn,
 *        AttitudeEstimator makes the attitude, ratesTowards() the rates when angles are asked,
 *        RateController the thrusts, given to motor; then the attitude is told to one listener,
 *        and all are published
 * @note The listener of imu, and the handler of an active object it is given. The calls of imu only
 *       deposit their data, the last of each kind, and wake the object; its thread runs the turns,
 *       one at a time, and is the only one that calls the estimator, the control, the motors and
 *       the listener, and that publishes.
 * @note Each turn gives motor four thrusts, once: those of the control at a sample, while READY;
 *       those of the turn before when it has no sample, while still READY; four 0 in any other
 *       state, or while the motors are cut, the control then held at its start.
 * @note Under the node `attitude` of telemetry, four groups at 1000 Hz, all at the time of the
 *       attitude told to the listener, published just after it is told: `angles` (`roll`, `pitch`
 *       and `heading`, deg, those of anglesOf()), `rate` (`x`, `y` and `z`, rad/s), `setpoint`
 *       (`x`, `y` and `z`, rad/s, and `throttle`), the rates that the turn asked for, and
 *       `thrusts` (`front_right`, `rear_left`, `front_left` and `rear_right`), those that it gave
 *       motor. A fifth one, `wanted.angles` (`roll` and `pitch`, deg, of the signs of `angles`),
 *       comes with them in a turn that is asked angles. A state other than READY publishes nothing.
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
     * @param motor What takes the thrusts, started before the object, whose thread is the only one
     *        that calls its apply(); must outlive the manager
     * @param filter What makes the orientation from the samples, given nothing by anyone else; must
     *        outlive the manager
     * @param events The active object whose handler is the manager, started by the program once
     *        init() succeeded; must outlive the manager
     * @param listener Told the attitude, at the end of a turn; must outlive the manager
     * @param observed A second filter, given what the first one is, whose angles are published and
     *        change nothing else; nullptr for none, else as filter
     */
    AttitudeManager(time::Clocks clocks,
                    diag::DiagManager &diag,
                    telemetry::TelemetryNode &parent,
                    motor::MotorManager &motor,
                    AbsAttitudeFilter &filter,
                    act::ao::AbsActiveObject<AttitudeEvent> &events,
                    AbsAttitudeListener &listener,
                    AbsAttitudeFilter *observed = nullptr);

    /** @brief Nothing special */
    ~AttitudeManager() override = default;

  public:
    /**
     * @brief Start the estimator and the control; the loop starts with the object
     * @note Called once, before the object starts.
     * @return Whether both started
     */
    bool init() override;

    /**
     * @brief Start the backup, in the thread of the object: the loop beats even if the IMU never
     *        tells anything
     * @note Defined here, through the one of the base, so that each file that includes this
     *       header instantiates the base's: a virtual function of a template left uninstantiated
     *       differs between compilers (portability-template-virtual-member-function), as in
     *       datalink.
     */
    void onStart() override
    {
        act::ao::AbsActiveObjectHandler<AttitudeEvent>::onStart();
        m_backup.startOnce(BACKUP_PERIOD);
    }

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
     * @brief Deposit what is asked of the control, for the turns from now on; the last one wins
     * @note From any thread, but not from an interrupt, as the deposits of imu. It wakes nothing:
     *       the next turn takes it. A setpoint given before the release of the motors is the one
     *       of the first thrusts after it.
     * @param setpoint The rates or the angles, and the throttle; kept until the next one, whatever
     *        the state is
     */
    void setSetpoint(const Setpoint &setpoint);

    /**
     * @brief Get the last attitude told to the listener
     * @note From any thread, but not from an interrupt, as the deposits of imu. In a call of the
     *       listener, it is the one that this call tells.
     * @return A copy; before the first one told, STARTING, with no orientation and no rate
     */
    [[nodiscard]] AttitudeData lastAttitude() const;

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

    /** @brief What a turn was asked, and what it asked for in turn */
    struct Asked
    {
        Setpoint setpoint;  ///< The setpoint that it took
        RateSetpoint rates; ///< What RateController was to follow for it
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
     * @brief Make a turn: give the estimator what is new, then control, then tell the listener,
     *        then publish
     * @param isBackup Whether the backup asks for it: then counted when the IMU told nothing
     */
    void turn(bool isBackup);

    /**
     * @brief Give motor the thrusts of the turn, once the estimator told its attitude, if any
     * @return What the turn was asked, and the rates it asked for
     */
    Asked control();

    /**
     * @brief Get the rates that a setpoint asks for, from the attitude told in the turn
     * @param setpoint The setpoint
     * @return Its own rates, or those towards its angles; nothing asked for angles with no
     *         orientation told, whose rates are not used
     */
    [[nodiscard]] RateSetpoint ratesOf(const Setpoint &setpoint) const;

    /**
     * @brief Publish the angles and the rate of an attitude, those it has, and the control if it
     *        is READY
     * @param data The attitude
     * @param asked What its turn was asked
     */
    void publish(const AttitudeData &data, const Asked &asked);

    /**
     * @brief Publish what is inside the loop at an attitude READY: the orientation, the offset
     *        learnt, the terms of the control, and the times of the turn
     * @param data The attitude, which has its orientation
     */
    void publishInside(const AttitudeData &data);

    /** @return The deposits since the last call, which are not given again */
    [[nodiscard]] Deposits takeDeposits();

    /** @return A copy of the last setpoint, which stays for the next turns */
    [[nodiscard]] Setpoint lastSetpoint() const;

  private:
    act::timer::AbsTimerManager &m_logical; ///< Read for the latency of a turn only
    motor::MotorManager &m_motor;
    act::ao::AbsActiveObject<AttitudeEvent> &m_events;
    AbsAttitudeListener &m_listener;
    AttitudeEstimator m_estimator;
    RateController m_controller;
    /** @brief What the estimator told in the turn that runs, if anything */
    std::optional<AttitudeData> m_told;
    motor::MotorThrusts m_thrusts; ///< Those of the last turn; stops before the first
    /** @brief The time of the last attitude published; none unless it was READY */
    std::optional<act::os::Clock::time_point> m_lastPublished;
    /** @brief From the sample of the turn to its thrusts, when the group of the times is on */
    act::os::Clock::duration m_latency{};

    telemetry::TelemetryNode m_node;           ///< `attitude`, above the groups
    telemetry::TelemetryGroup m_angles;        ///< The orientation, as angles
    telemetry::TelemetryGroup m_rate;          ///< The angular rate
    telemetry::TelemetryGroup m_setpointGroup; ///< The rates asked of the control
    telemetry::TelemetryGroup m_thrustsGroup;  ///< What motor is given
    telemetry::TelemetryNode m_wanted;         ///< `wanted`, above the group
    telemetry::TelemetryGroup m_wantedAngles;  ///< The angles asked, in angle only
    telemetry::TelemetryGroup m_orientation;   ///< The orientation, as the quaternion
    telemetry::TelemetryGroup m_offset;        ///< The offset of the gyroscope learnt
    telemetry::TelemetryGroup m_control;       ///< The terms of the control
    telemetry::TelemetryGroup m_loop;          ///< The times of the turns
    std::optional<ObservedAngles> m_observed;  ///< With an observed filter only

    /** @brief Held to write or take the deposits, the setpoint and the last attitude, for a copy
     *         only */
    mutable act::os::CriticalSection m_section;
    Deposits m_deposits;
    Setpoint m_setpoint;
    /** @brief The last one told; written by the loop only, which reads it without the section */
    AttitudeData m_lastAttitude;
    /** @brief Whether a wake-up of imu waits in the queue: set by the call of imu, cleared when it
     *         is handled or refused */
    std::atomic<bool> m_wakeUpWaits{false};

    std::atomic<std::uint32_t> m_overwrittenSamples{0};
    std::atomic<std::uint32_t> m_turnsWithoutSample{0};

    // The timer last: destroyed first, waiting for its call in progress, before what the call uses.
    act::timer::Timer m_backup; ///< BACKUP_PERIOD, on the logical clock
};

} // namespace quadrille::attitude
