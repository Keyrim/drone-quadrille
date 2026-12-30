#pragma once

#include "attitude/types/attitude_state.hpp"
#include "diag/services/logger.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/pilot_reference.hpp"
#include "flight/types/flight_mode.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/types/rc_state.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <string_view>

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
 * something else, an attitude that is not READY.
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
     * @brief Take a change of the state of the link: a switch seen off before it is forgotten, and
     *        any state but RECEIVING disarms
     * @param state The new state
     */
    void takeState(rc::RcState state);

    /**
     * @brief Take the switches of a frame: arm on a fresh gesture, go on flying, or stay cut
     * @param switches The switches
     */
    void takeFrame(const rc::RcSwitches &switches);

    /**
     * @brief Whether the drone may arm now; the first condition missing is logged
     * @param switches The switches of the frame that ends the gesture
     * @param attitude The attitude at that frame
     * @return true if every condition holds
     */
    [[nodiscard]] bool canArm(const rc::RcSwitches &switches,
                              const attitude::AttitudeData &attitude) const;

    /**
     * @brief What to tell once a frame is taken
     * @param switches The switches of the frame
     * @param attitude The attitude at that frame
     * @return ARMED; or the first condition missing for the next frame to arm, a switch still on
     *         among them; or READY
     */
    [[nodiscard]] FlightData dataAfter(const rc::RcSwitches &switches,
                                       const attitude::AttitudeData &attitude) const;

    /**
     * @brief Tell the listener, unless it was told the same last
     * @param data The data
     */
    void tell(const FlightData &data);

    /** @brief Let the motors turn, with the sticks of the frame that ends the gesture */
    void arm();

    /**
     * @brief While armed: disarm if there is a reason to
     * @param switches The switches of the frame
     * @param attitude The state of the attitude at that frame
     */
    void fly(const rc::RcSwitches &switches, attitude::AttitudeState attitude);

    /**
     * @brief Cut the motors, and log why if the drone was armed
     * @param what What is no longer as the flight needs it
     * @param state How it is
     */
    void disarm(std::string_view what, std::string_view state);

  private:
    diag::Logger m_logger;
    attitude::AttitudeManager &m_attitude;
    motor::MotorManager &m_motor;
    AbsFlightListener &m_listener;

    telemetry::TelemetryNode m_node;        ///< `flight`, above the group
    telemetry::TelemetryGroup m_stateGroup; ///< Whether the drone is armed, and its mode

    PilotReference m_reference; ///< The sticks, to attitude; started while the drone is armed

    bool m_isReady{false}; ///< init() was called
    bool m_isArmed{false}; ///< The motors are released
    /** @brief The mode of the last frame until the drone arms, then the one it armed in */
    FlightMode m_mode{FlightMode::ACRO};
    /** @brief Whether the last frame had the arm switch off, with no change of the link since */
    bool m_wasSwitchOff{false};
    FlightData m_told; ///< What the listener was told last, or is told first
};

} // namespace quadrille::flight
