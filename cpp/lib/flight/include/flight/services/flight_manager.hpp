#pragma once

#include "diag/services/logger.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/flight_actions.hpp"
#include "flight/services/flight_transitions.hpp"
#include "flight/services/pilot_reference.hpp"
#include "flight/types/arming_condition.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/types/rc_state.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <boost/sml.hpp>

#include <optional>

namespace quadrille::attitude
{
class AttitudeManager;
struct AttitudeData;
} // namespace quadrille::attitude

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::motor
{
class MotorManager;
} // namespace quadrille::motor

namespace quadrille::rc
{
struct RcSticksData;
struct RcSwitches;
struct RcSwitchesData;
} // namespace quadrille::rc

namespace quadrille::flight
{

class AbsFlightListener;

/**
 * @brief The arming: what lets the motors turn, on a fresh gesture of the pilot, and cuts them; and
 *        while armed, the sticks given to attitude, by its service, PilotReference
 *
 * The drone starts disarmed. It arms at a frame of the radio with the arm switch on that follows,
 * in the same link, a frame with it off, if at that frame the attitude is READY, the throttle low
 * and the tilt under ARMING_TILT_LIMIT; otherwise the switch must go off, then on, again. It
 * disarms on four things only: the arm switch off, a radio that is not RECEIVING, motors cut by
 * something else, an attitude that is not READY. These rules are the table of FlightTransitions.
 *
 * The mode, acro or angle, is that of the mode switch at the frame that arms, and stays until the
 * drone is disarmed, wherever the switch goes.
 *
 * @note The listener of rc. It has no thread, no queue and no timer: everything is done in the two
 *       calls of rc, in its thread, which is the only one that uses the manager once started. What
 *       it calls there may be called from any thread: setSetpoint() and lastAttitude() of attitude,
 *       cut(), release() and isCut() of motor. None of them waits for the loop.
 * @note The listener is told the state of the flight at each change: armed, ready to arm, or the
 *       first condition missing. What it is told is what arms: READY after a frame means that the
 *       same frame, with the arm switch on, would arm the drone.
 * @note Under the node `flight` of telemetry, the group `state` (143 Hz), channels `armed` and
 *       `angle` (1 or 0), tells whether the drone is armed, and in which mode, at each frame and at
 *       each change of the state of the link, at its time, once it is taken. From the first frame
 *       of a drone disarmed on, the mode is that of the switch.
 */
class FlightManager : public act::foundation::AbsManager, public rc::AbsRcListener
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the manager
     * @param parent The node of telemetry the node `flight` is made under, before the first
     *        configuration of telemetry is applied, else its group is refused; its tree must
     *        outlive the manager
     * @param attitude What takes the setpoint, and tells the attitude; must outlive the manager
     * @param motor What is cut and released; nothing else releases it. It must outlive the manager
     * @param listener Told the state of the flight at each change; must outlive the manager
     */
    FlightManager(diag::DiagManager &diag,
                  telemetry::TelemetryNode &parent,
                  attitude::AttitudeManager &attitude,
                  motor::MotorManager &motor,
                  AbsFlightListener &listener);

    /** @brief Nothing special */
    ~FlightManager() override = default;

  public:
    /**
     * @brief Cut the motors, and tell the listener that the radio is missing; from now on the drone
     *        may arm
     * @note Called once, before the object of rc starts.
     * @return true; nothing in it can fail
     */
    bool init() override;

    /**
     * @brief Take the sticks of a frame: given to attitude if the drone is armed, else kept, as the
     *        switches of the same frame, which come next, may arm it
     * @note In the thread of rc.
     * @param data The sticks
     */
    void onRcSticks(const rc::RcSticksData &data) override;

    /**
     * @brief Take the switches of a frame, or a change of the state of the link: arm, disarm, or
     *        change nothing
     * @note In the thread of rc. A call never both cuts the motors and releases them. Each call
     *       that leaves the drone disarmed, but for a link that comes up, cuts them, again if they
     *       are cut already. Before init(), it does nothing.
     * @param data The switches, or the new state of the link with none
     */
    void onRcSwitches(const rc::RcSwitchesData &data) override;

  private:
    /**
     * @brief Take a change of the state of the link
     * @param state The new state
     */
    void takeState(rc::RcState state);

    /**
     * @brief Take the switches of a frame, with the attitude at that frame
     * @param switches The switches
     */
    void takeFrame(const rc::RcSwitches &switches);

    /**
     * @brief What to tell once a frame is taken
     * @param switches The switches of the frame
     * @param missing The first condition missing at that frame, the arm switch not looked at
     * @return ARMED; or the first condition missing for the next frame to arm, a switch still on
     *         among them; or READY
     */
    [[nodiscard]] FlightData dataAfter(const rc::RcSwitches &switches,
                                       std::optional<ArmingCondition> missing) const;

    /**
     * @brief Tell the listener, unless it was told the same last
     * @param data The data
     */
    void tell(const FlightData &data);

    /** @return Whether the drone is armed */
    [[nodiscard]] bool isArmed() const;

  private:
    diag::Logger m_logger;
    attitude::AttitudeManager &m_attitude;
    AbsFlightListener &m_listener;

    telemetry::TelemetryNode m_node;        ///< `flight`, above the group
    telemetry::TelemetryGroup m_stateGroup; ///< Whether the drone is armed, and its mode

    PilotReference m_reference; ///< The sticks, to attitude; started while the drone is armed
    FlightActions m_actions;    ///< What the transitions do
    boost::sml::sm<FlightTransitions> m_machine; ///< The arming: its state, and when it changes

    bool m_isReady{false}; ///< init() was called
    FlightData m_told;     ///< What the listener was told last, or is told first
};

} // namespace quadrille::flight
