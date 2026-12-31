#pragma once

#include "diag/services/logger.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/flight_actions.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_transitions.hpp"
#include "flight/services/pilot_reference.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_event.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"

#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>
#include <boost/sml.hpp>

#include <atomic>
#include <cstddef>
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
 * @note The handler of an active object it is given: the state is decided in the thread of the
 *       object only, one event after the other. The inbox posts them, when something changes: a
 *       frame of the radio that says what the one before said wakes nothing. What is called from
 *       that thread may be called from any: lastAttitude() of attitude, cut(), release() and
 *       isCut() of motor. None of them waits for the loop.
 * @note The listener of rc, in the thread of rc: the sticks go to PilotReference at each frame, the
 *       switches to the inbox. Nothing is decided there.
 * @note The listener is told the state of the flight at each change: armed, ready to arm, or the
 *       first condition missing. What it is told is what arms: READY means that a frame which
 *       changes nothing but the arm switch, put on, would arm the drone.
 * @note Under the node `flight` of telemetry, the group `state` (143 Hz), channels `armed` and
 *       `angle` (1 or 0), tells whether the drone is armed, and in which mode, at each frame and at
 *       each change of the state of the link, at its time: once it is taken, from the thread of the
 *       object, when it posted an event; at once, with the last state, from that of rc, when it
 *       posted none. While the drone is disarmed, the mode is that of the switch.
 */
class FlightManager : public act::foundation::AbsManager,
                      public act::ao::AbsActiveObjectHandler<FlightEvent>,
                      public rc::AbsRcListener
{
  public:
    /** @brief The events the object of flight holds: every one that can wait. 4 frames of a full
     *         receive ring of rc, and 1 more that came meanwhile; 2 changes of the link, lost then
     *         up again; 1 wake-up; and the one handled. A program declares its object with it */
    static constexpr std::size_t QUEUE_CAPACITY = 4 + 1 + 2 + 1 + 1;

  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the manager
     * @param parent The node of telemetry the node `flight` is made under, before the first
     *        configuration of telemetry is applied, else its group is refused; its tree must
     *        outlive the manager
     * @param attitude What takes the setpoint, and tells the attitude; must outlive the manager
     * @param motor What is cut and released; nothing else releases it. It must outlive the manager
     * @param inbox The listener of attitude, which posts to the active object whose handler is the
     *        manager, started by the program once init() succeeded; must outlive the manager
     * @param listener Told the state of the flight at each change; must outlive the manager
     */
    FlightManager(diag::DiagManager &diag,
                  telemetry::TelemetryNode &parent,
                  attitude::AttitudeManager &attitude,
                  motor::MotorManager &motor,
                  FlightInbox &inbox,
                  AbsFlightListener &listener);

    /** @brief Nothing special */
    ~FlightManager() override = default;

  public:
    /**
     * @brief Cut the motors, and tell the listener that the radio is missing; from now on the drone
     *        may arm
     * @note Called once, before the object of flight starts, and that of rc.
     * @return true; nothing in it can fail
     */
    bool init() override;

    /**
     * @brief Do nothing as the thread starts
     * @note Defined, though the base does the same: whether its own one is instantiated otherwise
     *       differs between compilers (portability-template-virtual-member-function), as in
     *       AttitudeManager.
     */
    void onStart() override
    {
        act::ao::AbsActiveObjectHandler<FlightEvent>::onStart();
    }

    /**
     * @brief Take an event, in the thread of the object: arm, disarm, or change nothing
     * @note The attitude and the cut are those of the time of the call, and not of the post.
     * @param event What changed
     */
    void handle(const FlightEvent &event) override;

    /**
     * @brief Take the sticks of a frame: given to attitude if the drone is armed, else kept, as the
     *        switches of the same frame, which come next, may arm it
     * @note In the thread of rc.
     * @param data The sticks
     */
    void onRcSticks(const rc::RcSticksData &data) override;

    /**
     * @brief Pass the switches of a frame, or a change of the state of the link, to the inbox, and
     *        publish the state if it posted nothing
     * @note In the thread of rc. Before init(), it does nothing.
     * @param data The switches, or the new state of the link with none
     */
    void onRcSwitches(const rc::RcSwitchesData &data) override;

  private:
    /** @brief What the telemetry shows */
    struct Shown
    {
        bool isArmed; ///< Whether the drone is armed
        bool isAngle; ///< Whether its mode is angle; else, acro
    };

    /**
     * @brief Give the machine the switches of a frame
     * @param changed The switches, kept until the next ones, or the next change of the link
     * @param attitude The attitude, as handle() read it
     * @param wasAttitudeLost Whether it was not READY since the event before
     */
    void take(const FlightSwitches &changed,
              const attitude::AttitudeData &attitude,
              bool wasAttitudeLost);

    /**
     * @brief Give the machine a change of the state of the link; those of the attitude are not used
     * @param link The new state
     */
    void take(const FlightLink &link,
              const attitude::AttitudeData & /*attitude*/,
              bool /*wasAttitudeLost*/);

    /**
     * @brief Give the machine the attitude, and have it look at the cut
     * @param attitude The attitude, as handle() read it
     * @param wasAttitudeLost Whether it was not READY since the event before
     */
    void take(const FlightConditions & /*wakeUp*/,
              const attitude::AttitudeData &attitude,
              bool wasAttitudeLost);

    /**
     * @brief The first condition missing to arm, the arm switch not looked at
     * @param attitude The attitude, as handle() read it
     * @return RADIO without the switches of a frame of the link, else ATTITUDE, THROTTLE or TILT,
     *         in this order; empty if none is missing
     */
    [[nodiscard]] std::optional<ArmingCondition> firstMissing(
        const attitude::AttitudeData &attitude) const;

    /**
     * @brief What to tell once an event is taken
     * @param attitude The attitude, as handle() read it
     * @return ARMED; or the first condition missing for the next frame to arm, a switch still on
     *         among them; or READY
     */
    [[nodiscard]] FlightData dataAfter(const attitude::AttitudeData &attitude) const;

    /**
     * @brief Tell the listener, unless it was told the same last
     * @param data The data
     */
    void tell(const FlightData &data);

    /**
     * @brief Publish the state
     * @note From any thread: telemetry takes its lock.
     * @param time The time of the frame, or of the change of the link
     * @param shown The state
     */
    void publish(act::os::Clock::time_point time, Shown shown);

    /** @return Whether the drone is armed */
    [[nodiscard]] bool isArmed() const;

    /** @return The state as it is */
    [[nodiscard]] Shown shownNow() const;

  private:
    diag::Logger m_logger;
    attitude::AttitudeManager &m_attitude;
    FlightInbox &m_inbox;
    AbsFlightListener &m_listener;

    telemetry::TelemetryNode m_node;        ///< `flight`, above the group
    telemetry::TelemetryGroup m_stateGroup; ///< Whether the drone is armed, and its mode

    PilotReference m_reference; ///< The sticks, to attitude; started while the drone is armed
    FlightActions m_actions;    ///< What the transitions do
    boost::sml::sm<FlightTransitions> m_machine; ///< The arming: its state, and when it changes

    std::optional<rc::RcSwitches> m_switches; ///< The last ones; empty until those of a link
    FlightData m_told;                        ///< What the listener was told last, or is told first

    bool m_isReady{false}; ///< init() was called; read by the thread of rc, which starts after it
    /** @brief What a frame that changes nothing shows: set by the thread of flight, read by that of
     *         rc. In one, so that the mode is never that of another state */
    std::atomic<Shown> m_shown{Shown{.isArmed = false, .isAngle = false}};
    static_assert(std::atomic<Shown>::is_always_lock_free);
};

} // namespace quadrille::flight
