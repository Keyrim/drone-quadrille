#pragma once

#include "diag/services/logger.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/arming_conditions.hpp"
#include "flight/services/flight_actions.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_transitions.hpp"
#include "flight/services/pilot_reference.hpp"
#include "flight/types/flight_event.hpp"
#include "rc/constants/rc_constants.hpp"
#include "rc/services/abs_rc_listener.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_timer/timer.hpp>
#include <boost/sml.hpp>

#include <cstddef>
#include <cstdint>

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
 * What comes from outside is turned into events by FlightInbox, which posts them to an active
 * object. The manager is its handler: it keeps what each event says in ArmingConditions, then gives
 * it to the machine, whose table, FlightTransitions, holds every rule of the arming and of the
 * cuts.
 *
 * @note The state is decided in the thread of the object only, one event after the other.
 * @note The listener of rc, in the thread of rc: the sticks go to PilotReference at each frame, the
 *       switches to the inbox. Nothing is decided there.
 * @note The listener is told the state of the flight at each change: armed, ready to arm, or the
 *       first condition missing. What it is told is what arms: READY means that a frame which
 *       changes nothing but the arm switch, put on, would arm the drone.
 * @note Under the node `flight` of telemetry, the group `state`, channels `armed` and `angle` (1 or
 *       0), tells whether the drone is armed, and whether it flies in angle: once each event is
 *       taken, and at STATE_HZ while none comes; from the thread of the object only.
 */
class FlightManager : public act::foundation::AbsManager,
                      public act::ao::AbsActiveObjectHandler<FlightEvent>,
                      public rc::AbsRcListener
{
  public:
    /**
     * @brief The events the object of flight holds, while the handler keeps up: the longest burst
     * @note A program declares its object with it. The switches of each frame that rc tells in one
     *       turn, and of 1 more that came meanwhile; the link lost; the attitude lost, starting,
     *       then ready; a drone level, then not; a cut of motor; a PublishDue; and the event
     *       handled.
     */
    static constexpr std::size_t QUEUE_CAPACITY =
        (rc::MOST_FRAMES_A_TURN + 1) + 1 + 3 + 2 + 1 + 1 + 1;

    /** @brief How often the state is published while nothing changes, in Hz: a ground that comes
     *         late knows it within a tenth of a second */
    static constexpr std::uint16_t STATE_HZ = 10;

  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers: the logical clock times the telemetry; each must outlive
     *        the manager
     * @param diag The logs; must outlive the manager
     * @param parent The node of telemetry the node `flight` is made under, before the first
     *        configuration of telemetry is applied, else its group is refused; its tree must
     *        outlive the manager
     * @param attitude What takes the setpoint; must outlive the manager
     * @param motor What is cut and released; nothing else releases it. It must outlive the manager
     * @param inbox The listener of attitude, which posts to the active object whose handler is the
     *        manager, started by the program once init() succeeded; must outlive the manager
     * @param listener Told the state of the flight at each change; must outlive the manager
     */
    FlightManager(time::Clocks clocks,
                  diag::DiagManager &diag,
                  telemetry::TelemetryNode &parent,
                  attitude::AttitudeManager &attitude,
                  motor::MotorManager &motor,
                  FlightInbox &inbox,
                  AbsFlightListener &listener);

    /** @brief Nothing special */
    ~FlightManager() override = default;

    FlightManager(const FlightManager &) = delete;
    FlightManager(FlightManager &&) = delete;
    FlightManager &operator=(const FlightManager &) = delete;
    FlightManager &operator=(FlightManager &&) = delete;

  public:
    /**
     * @brief Tell the listener that the radio is missing, and open the inbox; from now on the drone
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
     * @brief Take an event, in the thread of the object: arm, disarm, or change nothing; then tell
     *        the listener if it changed something, and publish the state
     * @param event What happened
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
     * @brief Pass the switches of a frame, or a change of the state of the link, to the inbox
     * @note In the thread of rc.
     * @param data The switches, or the new state of the link with none
     */
    void onRcSwitches(const rc::RcSwitchesData &data) override;

  private:
    /** @return What to tell of the state of the machine: ARMED; or the first condition missing for
     *          the gesture to arm, a switch that must go off first among them; or READY */
    [[nodiscard]] FlightData dataNow() const;

    /** @brief Tell the listener the state as it is, unless it was told the same last */
    void tell();

    /** @brief Publish the state as it is */
    void publish();

    /** @return Whether the drone is armed */
    [[nodiscard]] bool isArmed() const;

  private:
    time::Clocks m_clocks;
    diag::Logger m_logger;
    FlightInbox &m_inbox;
    AbsFlightListener &m_listener;

    telemetry::TelemetryNode m_node;        ///< `flight`, above the group
    telemetry::TelemetryGroup m_stateGroup; ///< Whether the drone is armed, and in angle

    PilotReference m_reference;    ///< The sticks, to attitude; started while the drone is armed
    ArmingConditions m_conditions; ///< What the events said last
    FlightActions m_actions;       ///< What the transitions do
    boost::sml::sm<FlightTransitions> m_machine; ///< The arming: its state, and when it changes

    FlightData m_told; ///< What the listener was told last, or is told first

    // The timer last: destroyed first, waiting for its call in progress, before what the call uses.
    act::timer::Timer m_publishTimer; ///< The period of STATE_HZ, on the logical clock
};

} // namespace quadrille::flight
