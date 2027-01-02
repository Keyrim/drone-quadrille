#pragma once

#include "rc/models/rc_switches.hpp"
#include "rc/types/rc_state.hpp"

#include <act_os/clock.hpp>

#include <variant>

namespace quadrille::flight
{

/** @brief The switches of a frame that may change the state of the flight, or are the first of a
 *         link */
struct FlightSwitches
{
    act::os::Clock::time_point time; ///< The time of the frame, on the logical clock
    rc::RcSwitches switches;         ///< The switches
};

/** @brief A change of the state of the link of the radio */
struct FlightLink
{
    act::os::Clock::time_point time;          ///< The time of the change, on the logical clock
    rc::RcState state{rc::RcState::STARTING}; ///< The new state
};

/** @brief The attitude, the tilt or the cut of the motors may ask for something: a wake-up, one at
 *         most waiting; what they are is read when it is taken */
struct FlightConditions
{
    act::os::Clock::time_point time; ///< The time of the attitude told, on the logical clock
};

/** @brief What is posted to the active object of flight */
using FlightEvent = std::variant<FlightSwitches, FlightLink, FlightConditions>;

} // namespace quadrille::flight
