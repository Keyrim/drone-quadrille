#pragma once

#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/types/attitude_state.hpp"
#include "flight/types/flight_event.hpp"
#include "rc/models/rc_switches.hpp"

#include <act_ao/abs_active_object.hpp>

#include <atomic>
#include <optional>

namespace quadrille::attitude
{
struct AttitudeData;
} // namespace quadrille::attitude

namespace quadrille::motor
{
class MotorManager;
} // namespace quadrille::motor

namespace quadrille::rc
{
struct RcSwitchesData;
} // namespace quadrille::rc

namespace quadrille::flight
{

/**
 * @brief What wakes flight: it compares what it is told with what it was told before, and posts an
 *        event when that may change the state of the flight; it decides nothing
 * @note The listener of attitude. Each call says from which thread it comes: that of rc, the
 *       control loop, or that of flight.
 * @note The object it is given must hold the longest burst, while its handler keeps up: the link
 *       lost then up again, the switches of each frame that rc takes in one turn, one wake-up, and
 *       the event being handled. A post that it refuses is an assertion: a loss of the radio that
 *       is forgotten would leave the drone armed.
 */
class FlightInbox final : public attitude::AbsAttitudeListener
{
  public:
    /**
     * @brief Constructor
     * @param motor Asked whether the motors are cut; must outlive the inbox
     * @param events The active object of flight, which takes posts before it starts too; must
     *        outlive the inbox
     */
    FlightInbox(const motor::MotorManager &motor, act::ao::AbsActiveObject<FlightEvent> &events);

    /**
     * @brief Post the switches of a frame if they are not those posted last, the first of a link
     *        always; and each change of the state of the link
     * @note In the thread of rc.
     * @note While the drone is armed, the arm switch alone is compared: the mode and the throttle
     *       change nothing then. If they have moved meanwhile, the first frame once it is disarmed
     *       posts them.
     * @param data The switches, or the new state of the link with none
     * @return Whether an event was posted; if not, the frame changes nothing
     */
    bool onRcSwitches(const rc::RcSwitchesData &data);

    /**
     * @brief Wake flight, unless a wake-up waits already: when the state of the attitude changes;
     *        when the tilt crosses ARMING_TILT_LIMIT, looked at while disarmed only; and at each
     *        turn at which the motors are not as flight decided, cut while armed or released while
     *        not
     * @note In the control loop: it never waits and logs nothing. An attitude that is not READY is
     *       kept until takeAttitudeLoss().
     * @note Flight may have just cut or released the motors, and not have said it yet by
     *       setArmed(): it is then woken for nothing.
     * @param data The attitude
     */
    void onAttitude(const attitude::AttitudeData &data) override;

    /** @brief Take the wake-up: what changes from now on posts another one
     *  @note In the thread of flight, before it reads anything. */
    void clearWakeUp();

    /**
     * @brief Take the loss of the attitude, which is then forgotten
     * @note In the thread of flight, before it reads the attitude: a loss that comes in between is
     *       kept, and wakes it.
     * @return Whether the attitude was in a state other than READY since the last call, even if it
     *         is READY again
     */
    [[nodiscard]] bool takeAttitudeLoss();

    /**
     * @brief Say what flight decided: the cut of the motors is compared with it, and it says which
     *        switches have a value
     * @note In the thread of flight, once the motors are cut or released.
     * @param isArmed Whether the drone is armed; it is not at first
     */
    void setArmed(bool isArmed);

  private:
    /** @brief Whether the switches of a frame may change what those posted last made of the flight
     *  @param switches The switches */
    [[nodiscard]] bool hasValue(const rc::RcSwitches &switches) const;

    /** @brief Post an event that must not be lost: a refusal is an assertion */
    void post(const FlightEvent &event);

  private:
    const motor::MotorManager &m_motor;
    act::ao::AbsActiveObject<FlightEvent> &m_events;

    // Of the thread of rc.
    /** @brief Those posted last; empty until the first frame of a link */
    std::optional<rc::RcSwitches> m_lastSwitches;

    // Of the control loop.
    attitude::AttitudeState m_lastState{attitude::AttitudeState::STARTING}; ///< The one told last
    /** @brief Whether the tilt was under its limit at the last attitude; empty if not looked at */
    std::optional<bool> m_wasLevel;

    /** @brief Whether a wake-up waits: set by the control loop, cleared by the thread of flight */
    std::atomic<bool> m_wakeUpWaits{false};
    /** @brief Whether an attitude was not READY: set by the control loop before it wakes flight,
     *         cleared by the thread of flight */
    std::atomic<bool> m_wasAttitudeLost{false};
    /** @brief Set by the thread of flight, read by the control loop and by the thread of rc */
    std::atomic<bool> m_isArmed{false};
};

} // namespace quadrille::flight
