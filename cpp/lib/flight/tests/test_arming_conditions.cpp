#include "attitude/types/attitude_state.hpp"
#include "flight/services/arming_conditions.hpp"
#include "flight/types/arming_condition.hpp"
#include "flight/types/flight_event.hpp"
#include "rc/models/rc_switches.hpp"

#include <gtest/gtest.h>

#include <optional>

namespace quadrille::flight
{
namespace
{

    using attitude::AttitudeState;

    /** @brief The arm switch off, the throttle down, then up */
    constexpr rc::RcSwitches LOW{.armed = false, .angle = false, .isThrottleLow = true};
    constexpr rc::RcSwitches HIGH{.armed = false, .angle = false, .isThrottleLow = false};

    TEST(ArmingConditionsTest, TellsTheFirstMissingInOrder)
    {
        ArmingConditions conditions;
        EXPECT_EQ(conditions.firstMissing(), ArmingCondition::RADIO);
        conditions.take(SwitchesChanged{HIGH});
        EXPECT_EQ(conditions.firstMissing(), ArmingCondition::ATTITUDE);
        conditions.take(AttitudeReady{});
        EXPECT_EQ(conditions.firstMissing(), ArmingCondition::THROTTLE);
        conditions.take(SwitchesChanged{LOW});
        EXPECT_EQ(conditions.firstMissing(), ArmingCondition::TILT);
        conditions.take(LevelChanged{true});
        EXPECT_EQ(conditions.firstMissing(), std::nullopt);
    }

    TEST(ArmingConditionsTest, EachIsLostAlone)
    {
        ArmingConditions conditions;
        conditions.take(SwitchesChanged{LOW});
        conditions.take(AttitudeReady{});
        conditions.take(LevelChanged{true});
        ASSERT_EQ(conditions.firstMissing(), std::nullopt);

        conditions.take(LevelChanged{false});
        EXPECT_EQ(conditions.firstMissing(), ArmingCondition::TILT);
        conditions.take(LevelChanged{true});
        conditions.take(AttitudeNotReady{AttitudeState::LOST});
        EXPECT_EQ(conditions.firstMissing(), ArmingCondition::ATTITUDE);
        EXPECT_EQ(conditions.attitudeState(), AttitudeState::LOST);
        conditions.take(AttitudeNotReady{AttitudeState::STARTING});
        EXPECT_EQ(conditions.attitudeState(), AttitudeState::STARTING);
        conditions.take(AttitudeReady{});
        conditions.take(LinkDown{});
        EXPECT_EQ(conditions.firstMissing(), ArmingCondition::RADIO);
        // The switches are those of the next link.
        conditions.take(SwitchesChanged{LOW});
        EXPECT_EQ(conditions.firstMissing(), std::nullopt);
    }

    TEST(ArmingConditionsTest, TheOtherEventsChangeNothing)
    {
        ArmingConditions conditions;
        conditions.take(SwitchesChanged{LOW});
        conditions.take(AttitudeReady{});
        conditions.take(LevelChanged{true});

        conditions.take(MotorsCut{});
        conditions.take(PublishDue{});

        EXPECT_EQ(conditions.firstMissing(), std::nullopt);
    }

} // namespace
} // namespace quadrille::flight
