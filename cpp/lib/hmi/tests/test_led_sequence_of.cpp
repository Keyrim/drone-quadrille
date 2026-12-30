#include "flight/models/flight_data.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_state.hpp"
#include "hmi/utilities/led_sequence_of.hpp"
#include "led/types/led_sequence.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <utility>

namespace quadrille::hmi
{
namespace
{

    using flight::ArmingCondition;
    using flight::FlightData;
    using flight::FlightState;
    using led::LedSequence;

    TEST(LedSequenceOfTest, EachStateHasItsSequence)
    {
        const std::array<std::pair<FlightData, LedSequence>, 7> cases{{
            {{.state = FlightState::READY, .missing = {}}, LedSequence::ONE_FLASH},
            {{.state = FlightState::NOT_READY, .missing = ArmingCondition::RADIO},
             LedSequence::TWO_FLASHES},
            {{.state = FlightState::NOT_READY, .missing = ArmingCondition::ATTITUDE},
             LedSequence::THREE_FLASHES},
            {{.state = FlightState::NOT_READY, .missing = ArmingCondition::ARM_SWITCH},
             LedSequence::FOUR_FLASHES},
            {{.state = FlightState::NOT_READY, .missing = ArmingCondition::THROTTLE},
             LedSequence::FOUR_FLASHES},
            {{.state = FlightState::NOT_READY, .missing = ArmingCondition::TILT},
             LedSequence::FOUR_FLASHES},
            {{.state = FlightState::ARMED, .missing = {}}, LedSequence::FAST_FLASHES},
        }};
        for (std::size_t k = 0; k < cases.size(); ++k)
        {
            EXPECT_EQ(ledSequenceOf(cases.at(k).first), cases.at(k).second) << "case " << k;
        }
    }

} // namespace
} // namespace quadrille::hmi
