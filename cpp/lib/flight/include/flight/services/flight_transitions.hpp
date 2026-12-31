#pragma once

#include "attitude/models/attitude_data.hpp"
#include "attitude/types/attitude_state.hpp"
#include "flight/services/flight_actions.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_mode.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/types/rc_state.hpp"

#include <boost/sml.hpp>

#include <optional>

namespace quadrille::flight
{

/** @brief The arming, as the table of transitions of a boost::sml::sm, which is given the
 *         FlightActions that it calls; and nothing else */
struct FlightTransitions
{
    // The states, which only have a name.

    /** @brief Disarmed, and the arm switch must go off first; the state of the start */
    struct SwitchNotSeenOff;

    /** @brief Disarmed, and the arm switch was off at the last frame, with no change of the link
     *         since: put on, it is a fresh gesture */
    struct SwitchSeenOff;

    /** @brief The motors are released */
    struct Armed;

    /** @brief Event: the switches of a frame of the radio */
    struct SwitchesTaken
    {
        const rc::RcSwitches &switches;         ///< The switches
        const attitude::AttitudeData &attitude; ///< The attitude as they are taken
        /** @brief The first condition missing to arm, the arm switch not looked at; empty for none
         */
        std::optional<ArmingCondition> missing;
        /** @brief Whether the attitude was not READY since the event before, even for a while */
        bool wasAttitudeLost{false};
    };

    /** @brief Event: the attitude or the cut of the motors may have changed */
    struct ConditionsTaken
    {
        const attitude::AttitudeData &attitude; ///< The attitude as the event is taken
        /** @brief Whether the attitude was not READY since the event before, even for a while */
        bool wasAttitudeLost{false};
    };

    /** @brief Event: the link of the radio is RECEIVING */
    struct LinkUp
    {
    };

    /** @brief Event: the link of the radio is not RECEIVING */
    struct LinkDown
    {
        rc::RcState state; ///< What it is
    };

    /**
     * @brief Get the table
     * @note For a state and an event, the first line whose condition holds is taken. With no line,
     *       nothing changes.
     * @return The transitions: the state, the event, its condition, what is done, the next state,
     *         the same one if none is written
     */
    auto operator()() const
    {
        using boost::sml::event;
        using boost::sml::state;

        // The conditions.
        const auto isSwitchOff = [](const SwitchesTaken &taken) { return !taken.switches.armed; };
        const auto isNoneMissing = [](const SwitchesTaken &taken) {
            return !taken.missing.has_value();
        };
        const auto isCutElsewhere = [](FlightActions &actions) { return actions.isCut(); };
        // READY again is not enough: attitude turns the motors again by itself, and only a gesture
        // of the pilot may. Of an armed drone only: a loss that is over does not refuse a gesture.
        const auto isNotReady = [](const auto &taken) {
            return taken.wasAttitudeLost || taken.attitude.state != attitude::AttitudeState::READY;
        };

        // What is done while disarmed. The mode follows its switch up to the frame that arms, and
        // no further. The motors are cut again at each event: whatever released them, they turn
        // only once armed here.
        const auto followMode = [](const SwitchesTaken &taken, FlightActions &actions) {
            actions.followMode(taken.switches.angle ? FlightMode::ANGLE : FlightMode::ACRO);
        };
        const auto cut = [](FlightActions &actions) { actions.cut(); };
        const auto stayCut = [followMode](const SwitchesTaken &taken, FlightActions &actions) {
            followMode(taken, actions);
            actions.cut();
        };
        const auto refuse = [stayCut](const SwitchesTaken &taken, FlightActions &actions) {
            if (taken.missing.has_value())
            {
                actions.refuse(*taken.missing, taken.attitude);
            }
            stayCut(taken, actions);
        };
        const auto arm = [followMode](const SwitchesTaken &taken, FlightActions &actions) {
            followMode(taken, actions);
            actions.arm();
        };

        // What disarms.
        const auto disarmBySwitch = [](FlightActions &actions) {
            actions.disarm("the arm switch", "off");
        };
        const auto disarmByMotor = [](FlightActions &actions) {
            actions.disarm("motor", "cut by something else");
        };
        const auto disarmByAttitude = [](const auto &taken, FlightActions &actions) {
            // Why it is cut, and not how it is now: it may be starting, or READY, already.
            const attitude::AttitudeState state =
                taken.wasAttitudeLost ? attitude::AttitudeState::LOST : taken.attitude.state;
            actions.disarm("the attitude", attitude::attitudeStateName(state));
        };
        const auto disarmByRadio = [](const LinkDown &link, FlightActions &actions) {
            actions.disarm("the radio", rc::rcStateName(link.state));
        };

        // clang-format off: a table is read by its columns, one transition a line
        return boost::sml::make_transition_table(
            *state<SwitchNotSeenOff> + event<SwitchesTaken>   [isSwitchOff]    / stayCut          = state<SwitchSeenOff>,
             state<SwitchNotSeenOff> + event<SwitchesTaken>                    / stayCut,
             state<SwitchNotSeenOff> + event<ConditionsTaken>                  / cut,
             state<SwitchNotSeenOff> + event<LinkDown>                         / cut,

             state<SwitchSeenOff>    + event<SwitchesTaken>   [isSwitchOff]    / stayCut,
             state<SwitchSeenOff>    + event<SwitchesTaken>   [isNoneMissing]  / arm              = state<Armed>,
             state<SwitchSeenOff>    + event<SwitchesTaken>                    / refuse           = state<SwitchNotSeenOff>,
             state<SwitchSeenOff>    + event<ConditionsTaken>                  / cut,
             state<SwitchSeenOff>    + event<LinkUp>                                              = state<SwitchNotSeenOff>,
             state<SwitchSeenOff>    + event<LinkDown>                         / cut              = state<SwitchNotSeenOff>,

             state<Armed>            + event<SwitchesTaken>   [isSwitchOff]    / disarmBySwitch   = state<SwitchSeenOff>,
             state<Armed>            + event<SwitchesTaken>   [isCutElsewhere] / disarmByMotor    = state<SwitchNotSeenOff>,
             state<Armed>            + event<SwitchesTaken>   [isNotReady]     / disarmByAttitude = state<SwitchNotSeenOff>,
             state<Armed>            + event<ConditionsTaken> [isCutElsewhere] / disarmByMotor    = state<SwitchNotSeenOff>,
             state<Armed>            + event<ConditionsTaken> [isNotReady]     / disarmByAttitude = state<SwitchNotSeenOff>,
             state<Armed>            + event<LinkDown>                         / disarmByRadio    = state<SwitchNotSeenOff>
        );
        // clang-format on
    }
};

} // namespace quadrille::flight
