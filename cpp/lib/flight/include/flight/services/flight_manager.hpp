#pragma once

#include "diag/services/logger.hpp"
#include "rc/models/rc_commands.hpp"
#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "rc/types/rc_state.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <string_view>

namespace quadrille::attitude
{
class AttitudeManager;
} // namespace quadrille::attitude

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::motor
{
class MotorManager;
} // namespace quadrille::motor

namespace quadrille::flight
{

/**
 * @brief The arming: what lets the motors turn, on a fresh gesture of the pilot, and cuts them; and
 *        while armed, the sticks given to attitude as rates and a throttle
 *
 * The drone starts disarmed. It arms at a frame of the radio with the arm switch on that follows,
 * in the same link, a frame with it off, if at that frame the attitude is READY, the throttle under
 * ARMING_THROTTLE_LIMIT and the tilt under ARMING_TILT_LIMIT; otherwise the switch must go off,
 * then on, again. It disarms on three things only: the arm switch off, a radio that is not
 * RECEIVING, an attitude that is not READY.
 *
 * @note The listener of rc. It has no thread, no queue and no timer: everything is done in
 *       onRcData(), in the thread of rc, which is the only one that uses the manager once started.
 *       What it calls there may be called from any thread: setSetpoint() and lastAttitude() of
 *       attitude, cut() and release() of motor. None of them waits for the loop.
 * @note Under the node `flight` of telemetry, the group `state` (143 Hz), channel `armed` (1 or 0),
 *       tells at the time of each frame whether the drone is armed once the frame is taken. A
 *       change of the state of the link publishes nothing.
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
     */
    FlightManager(diag::DiagManager &diag,
                  telemetry::TelemetryNode &parent,
                  attitude::AttitudeManager &attitude,
                  motor::MotorManager &motor);

    /** @brief Nothing special */
    ~FlightManager() override = default;

  public:
    /**
     * @brief Cut the motors; from now on the drone may arm
     * @note Called once, before the object of rc starts.
     * @return true; nothing in it can fail
     */
    bool init() override;

    /**
     * @brief Take a frame of the radio, or a change of the state of its link: arm, disarm, or give
     *        the sticks to attitude
     * @note In the thread of rc. A call never both cuts the motors and releases them. Each call
     *       that leaves the drone disarmed, but for a link that comes up, cuts them, again if they
     *       are cut already. Before init(), it does nothing.
     * @param data The data of rc
     */
    void onRcData(const rc::RcData &data) override;

  private:
    /**
     * @brief Take a change of the state of the link: a switch seen off before it is forgotten, and
     *        any state but RECEIVING disarms
     * @param state The new state
     */
    void takeState(rc::RcState state);

    /**
     * @brief Take the commands of a frame: arm on a fresh gesture, go on flying, or stay cut
     * @param commands The commands
     */
    void takeFrame(const rc::RcCommands &commands);

    /**
     * @brief Whether the drone may arm now; the first condition missing is logged
     * @param commands The commands of the frame that ends the gesture
     * @return true if every condition holds
     */
    [[nodiscard]] bool canArm(const rc::RcCommands &commands) const;

    /**
     * @brief Let the motors turn, with the sticks of the frame
     * @param commands The commands of the frame that ends the gesture
     */
    void arm(const rc::RcCommands &commands);

    /**
     * @brief While armed: disarm if there is a reason to, else give the sticks to attitude
     * @param commands The commands of the frame
     */
    void fly(const rc::RcCommands &commands);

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

    telemetry::TelemetryNode m_node;        ///< `flight`, above the group
    telemetry::TelemetryGroup m_stateGroup; ///< Whether the drone is armed

    bool m_isReady{false}; ///< init() was called
    bool m_isArmed{false}; ///< The motors are released
    /** @brief Whether the last frame had the arm switch off, with no change of the link since */
    bool m_wasSwitchOff{false};
};

} // namespace quadrille::flight
