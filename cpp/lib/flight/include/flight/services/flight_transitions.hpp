#pragma once

#include "attitude/types/attitude_state.hpp"
#include "flight/services/arming_conditions.hpp"
#include "flight/services/flight_actions.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_event.hpp"
#include "flight/types/flight_mode.hpp"

#include <boost/sml.hpp>

#include <optional>

namespace quadrille::flight
{

/** @brief The arming, as the table of transitions of a boost::sml::sm, whose events are those of
 *         flight. It asks the ArmingConditions and calls the FlightActions, and nothing else */
struct FlightTransitions
{
    // The states, which only have a name.

    /** @brief Disarmed, and the arm switch must go off first; the state of the start */
    struct SwitchNotSeenOff;

    /** @brief Disarmed, and the arm switch was off at the last frame, with no loss of the link
     *         since: put on, it is a fresh gesture */
    struct SwitchSeenOff;

    /** @brief The motors are released */
    struct Armed;

    /**
     * @brief Get the table
     * @note For a state and an event, the first line whose condition holds is taken. With no line,
     *       nothing changes.
     * @return The transitions: the state, the event, its condition, what is done, the next state
     */
    auto operator()() const
    {
        using boost::sml::event;
        using boost::sml::state;

        // The conditions.
        const auto isOff = [](const SwitchesChanged &changed) { return !changed.switches.armed; };
        const auto isOn = [](const SwitchesChanged &changed) { return changed.switches.armed; };
        const auto mayArm = [](const SwitchesChanged &changed, const ArmingConditions &conditions) {
            return changed.switches.armed && !conditions.firstMissing().has_value();
        };

        // What is done.
        const auto arm = [](const SwitchesChanged &changed, FlightActions &actions) {
            actions.arm(changed.switches.angle ? FlightMode::ANGLE : FlightMode::ACRO);
        };
        const auto refuse = [](const ArmingConditions &conditions, FlightActions &actions) {
            const std::optional<ArmingCondition> missing = conditions.firstMissing();
            if (missing.has_value())
            {
                actions.refuse(*missing, conditions.attitudeState());
            }
        };
        const auto disarmBySwitch = [](FlightActions &actions) {
            actions.disarm("the arm switch", "off");
        };
        const auto disarmByRadio = [](FlightActions &actions) {
            actions.disarm("the radio", "lost");
        };
        const auto disarmByAttitude = [](const AttitudeNotReady &notReady, FlightActions &actions) {
            actions.disarm("the attitude", attitude::attitudeStateName(notReady.state));
        };
        const auto disarmByMotor = [](FlightActions &actions) {
            actions.disarm("motor", "cut by something else");
        };

        // clang-format off: a table is read by its columns, one transition a line
        return boost::sml::make_transition_table(
            *state<SwitchNotSeenOff> + event<SwitchesChanged>  [isOff]                     = state<SwitchSeenOff>,

             state<SwitchSeenOff>    + event<SwitchesChanged>  [mayArm] / arm              = state<Armed>,
             state<SwitchSeenOff>    + event<SwitchesChanged>  [isOn]   / refuse           = state<SwitchNotSeenOff>,
             state<SwitchSeenOff>    + event<LinkDown>                                     = state<SwitchNotSeenOff>,

             state<Armed>            + event<SwitchesChanged>  [isOff]  / disarmBySwitch   = state<SwitchSeenOff>,
             state<Armed>            + event<LinkDown>                  / disarmByRadio    = state<SwitchNotSeenOff>,
             state<Armed>            + event<AttitudeNotReady>          / disarmByAttitude = state<SwitchNotSeenOff>,
             state<Armed>            + event<MotorsCut>                 / disarmByMotor    = state<SwitchNotSeenOff>
        );
        // clang-format on
    }
};

} // namespace quadrille::flight
