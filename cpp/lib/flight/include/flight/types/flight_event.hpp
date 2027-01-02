#pragma once

#include "attitude/types/attitude_state.hpp"
#include "rc/models/rc_switches.hpp"

#include <variant>

// The events of flight: each says what happened, and nothing is read again when it is taken.
namespace quadrille::flight
{

/** @brief The switches of a frame that are not those of the frame before, or the first of a link */
struct SwitchesChanged
{
    rc::RcSwitches switches; ///< The switches, as they are now
};

/** @brief The link of the radio is lost; the next SwitchesChanged says that it is up again */
struct LinkDown
{
};

/** @brief The attitude is known from now on */
struct AttitudeReady
{
};

/** @brief The attitude is not known any more, or is not for another reason */
struct AttitudeNotReady
{
    attitude::AttitudeState state{attitude::AttitudeState::LOST}; ///< What it is; never READY
};

/** @brief The drone has become level enough to arm, or is not any more */
struct LevelChanged
{
    bool isLevel{}; ///< Whether it is
};

/** @brief motor has cut the motors by itself */
struct MotorsCut
{
};

/** @brief The state of flight is to be published again, whether it has changed or not */
struct PublishDue
{
};

/** @brief What is posted to the active object of flight */
using FlightEvent = std::variant<SwitchesChanged,
                                 LinkDown,
                                 AttitudeReady,
                                 AttitudeNotReady,
                                 LevelChanged,
                                 MotorsCut,
                                 PublishDue>;

} // namespace quadrille::flight
