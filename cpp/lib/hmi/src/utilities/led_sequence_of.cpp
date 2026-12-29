#include "hmi/utilities/led_sequence_of.hpp"

#include "flight/models/flight_data.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_state.hpp"
#include "led/types/led_sequence.hpp"

namespace quadrille::hmi
{

namespace
{

    /** @brief The sequence of a condition missing */
    led::LedSequence sequenceWithout(flight::ArmingCondition missing)
    {
        // No default: a condition added later does not compile without its sequence.
        switch (missing)
        {
            case flight::ArmingCondition::RADIO:
                break;
            case flight::ArmingCondition::ATTITUDE:
                return led::LedSequence::THREE_FLASHES;
            case flight::ArmingCondition::ARM_SWITCH:
            case flight::ArmingCondition::THROTTLE:
            case flight::ArmingCondition::TILT:
                return led::LedSequence::FOUR_FLASHES;
        }
        return led::LedSequence::TWO_FLASHES;
    }

} // namespace

led::LedSequence ledSequenceOf(const flight::FlightData &data)
{
    switch (data.state)
    {
        case flight::FlightState::NOT_READY:
            break;
        case flight::FlightState::READY:
            return led::LedSequence::ONE_FLASH;
        case flight::FlightState::ARMED:
            return led::LedSequence::FAST_FLASHES;
    }
    // Never told with nothing missing: the radio then, as the data are by default.
    return sequenceWithout(data.missing.value_or(flight::ArmingCondition::RADIO));
}

} // namespace quadrille::hmi
