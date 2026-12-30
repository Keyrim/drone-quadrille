#pragma once

#include <cstdint>

namespace quadrille::flight
{

/** @brief What the arming needs, in the order it is looked at */
enum class ArmingCondition : std::uint8_t
{
    RADIO,      ///< The radio is RECEIVING
    ATTITUDE,   ///< The attitude is READY
    ARM_SWITCH, ///< The arm switch is off: left on, it must go off first, for the gesture is fresh
    THROTTLE,   ///< The throttle is under ARMING_THROTTLE_LIMIT
    TILT        ///< The tilt is under ARMING_TILT_LIMIT
};

} // namespace quadrille::flight
