#pragma once

#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/types/attitude_state.hpp"
#include "flight/types/flight_event.hpp"
#include "rc/models/rc_switches.hpp"

#include <act_ao/abs_active_object.hpp>

#include <atomic>
#include <cstdint>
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
 * @brief What turns what flight is told into its events: it compares with what it was told before,
 *        and posts what has changed. It decides nothing, and does not know whether the drone is
 *        armed
 * @note The listener of attitude. Each call says from which thread it comes.
 * @note The object it is given holds FlightManager::QUEUE_CAPACITY events. A post that it refuses
 *       is an assertion, but for PublishDue: a loss of the radio that is forgotten would leave the
 *       drone armed.
 */
class FlightInbox final : public attitude::AbsAttitudeListener
{
  public:
    /**
     * @brief Constructor
     * @param motor Asked whether it has cut the motors by itself; must outlive the inbox
     * @param events The active object of flight; must outlive the inbox
     */
    FlightInbox(const motor::MotorManager &motor, act::ao::AbsActiveObject<FlightEvent> &events);

    /**
     * @brief Post from now on; until then, what is told is dropped, as nobody may ever take it
     * @note Called once flight is ready to handle the events. What attitude is then is posted at
     *       the next attitude told.
     */
    void open();

    /**
     * @brief Post the switches of a frame if they are not those of the frame before, the first of a
     *        link always; and a link that is no longer RECEIVING
     * @note In the thread of rc.
     * @param data The switches, or the new state of the link with none
     */
    void onRcSwitches(const rc::RcSwitchesData &data);

    /**
     * @brief Post a change of the state of the attitude, a drone that becomes level or is not any
     *        more, and a cut that motor has made by itself
     * @note In the control loop: it never waits and logs nothing.
     * @param data The attitude
     */
    void onAttitude(const attitude::AttitudeData &data) override;

    /**
     * @brief Post that the state of flight is to be published; refused, it is dropped, as the next
     *        one says the same
     * @note In the thread of the timers.
     */
    void onPublishDue();

  private:
    /** @brief Post an event that must not be lost: a refusal is an assertion */
    void post(const FlightEvent &event);

  private:
    const motor::MotorManager &m_motor;
    act::ao::AbsActiveObject<FlightEvent> &m_events;

    std::atomic<bool> m_isOpen{false}; ///< Set by the start-up, read by each thread that tells

    // Of the thread of rc.
    std::optional<rc::RcSwitches> m_switches; ///< Those posted last; empty until those of a link

    // Of the control loop: what was posted last, or what flight takes for it at first.
    attitude::AttitudeState m_attitude{attitude::AttitudeState::STARTING}; ///< Its state
    bool m_isLevel{false};                                                 ///< Whether it is level
    std::uint32_t m_motorCuts{0}; ///< The cuts that motor had made by itself
};

} // namespace quadrille::flight
