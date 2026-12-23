#include "sim/constants/gazebo_model.hpp"
#include "sim/models/sim_motors.hpp"
#include "sim/utilities/sim_motors_of.hpp"

#include <gtest/gtest.h>

#include <gz/math/Vector3.hh>
#include <sdf/Element.hh>
#include <sdf/Joint.hh>
#include <sdf/JointAxis.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/Types.hh>

#include <algorithm>
#include <array>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace quadrille::sim
{
namespace
{

    constexpr std::size_t MOTORS = 4; ///< The motors of the drone

    /** @brief Where a rotor is, and the way it turns */
    struct RotorPlace
    {
        std::string_view name;      ///< The place, for the messages
        double forward;             ///< The sign of its X: 1 at the front, -1 at the rear
        double left;                ///< The sign of its Y: 1 on the left, -1 on the right
        std::string_view direction; ///< Seen from above: ccw counterclockwise, cw clockwise
    };

    /** @brief The rotors, from 0, each at the place whose command it takes, with the way that the
     *         motor of this place is to turn (docs/architecture/components/motor.md) */
    constexpr std::array<RotorPlace, MOTORS> ROTORS{{
        {.name = "front right", .forward = 1.0, .left = -1.0, .direction = "ccw"},
        {.name = "rear left", .forward = -1.0, .left = 1.0, .direction = "ccw"},
        {.name = "front left", .forward = 1.0, .left = 1.0, .direction = "cw"},
        {.name = "rear right", .forward = -1.0, .left = -1.0, .direction = "cw"},
    }};

    /** @return The name of the joint of a rotor, under which Gazebo publishes its speed */
    std::string jointNameOf(std::size_t rotor)
    {
        return "rotor_" + std::to_string(rotor) + "_joint";
    }

    /** @brief The frame of the drone, the SDF that holds its motors (gazebo/common/) */
    class GazeboModelTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            const sdf::Errors errors = m_root.Load(QUADRILLE_QUAD_FRAME_SDF);
            ASSERT_TRUE(errors.empty()) << errors.front().Message();
            ASSERT_NE(m_root.Model(), nullptr);
            for (sdf::ElementPtr plugin = m_root.Model()->Element()->FindElement("plugin");
                 plugin != nullptr;
                 plugin = plugin->GetNextElement("plugin"))
            {
                if (plugin->Get<std::string>("name") == "gz::sim::systems::MulticopterMotorModel")
                {
                    m_motors.push_back(plugin);
                }
            }
            ASSERT_EQ(m_motors.size(), MOTORS);
        }

        /** @return The plugin of the motor that takes the command of a rotor, null if none does */
        [[nodiscard]] sdf::ElementPtr motorOf(std::size_t rotor) const
        {
            const auto motor = std::ranges::find_if(m_motors, [rotor](const sdf::ElementPtr &each) {
                return each->Get<std::size_t>("actuator_number") == rotor;
            });
            return motor == m_motors.end() ? nullptr : *motor;
        }

        /** @return The joint of a rotor, null if it does not exist */
        [[nodiscard]] const sdf::Joint *jointOf(std::size_t rotor) const
        {
            return m_root.Model()->JointByName(jointNameOf(rotor));
        }

        sdf::Root m_root;                      ///< The file, as Gazebo reads it
        std::vector<sdf::ElementPtr> m_motors; ///< The plugin of each motor
    };

    TEST_F(GazeboModelTest, HighestSpeedOfEachRotorIsThatOfTheCode)
    {
        for (const sdf::ElementPtr &motor : m_motors)
        {
            EXPECT_DOUBLE_EQ(motor->Get<double>("maxRotVelocity"), MOST_ROTOR_SPEED);
        }
    }

    TEST_F(GazeboModelTest, SlowdownOfEachRotorIsThatOfTheCode)
    {
        for (const sdf::ElementPtr &motor : m_motors)
        {
            EXPECT_DOUBLE_EQ(motor->Get<double>("rotorVelocitySlowdownSim"), ROTOR_SPEED_SLOWDOWN);
        }
    }

    TEST_F(GazeboModelTest, EachMotorListensOnTheTopicOfTheCode)
    {
        const SimMotors motors = simMotorsOf("quad");
        for (const sdf::ElementPtr &motor : m_motors)
        {
            EXPECT_EQ("/" + motor->Get<std::string>("robotNamespace") + "/" +
                          motor->Get<std::string>("commandSubTopic"),
                      motors.topic);
        }
    }

    TEST_F(GazeboModelTest, EachRotorTakesItsOwnCommand)
    {
        for (std::size_t rotor = 0; rotor < MOTORS; ++rotor)
        {
            const sdf::ElementPtr motor = motorOf(rotor);
            ASSERT_NE(motor, nullptr) << rotor;
            const sdf::Joint *joint = jointOf(rotor);
            ASSERT_NE(joint, nullptr) << rotor;
            EXPECT_EQ(motor->Get<std::string>("jointName"), joint->Name());
            EXPECT_EQ(motor->Get<std::string>("linkName"), joint->ChildName());
        }
    }

    TEST_F(GazeboModelTest, EachRotorIsAtItsPlace)
    {
        for (std::size_t rotor = 0; rotor < MOTORS; ++rotor)
        {
            const RotorPlace &place = ROTORS.at(rotor);
            const sdf::Joint *joint = jointOf(rotor);
            ASSERT_NE(joint, nullptr) << place.name;
            const sdf::Link *link = m_root.Model()->LinkByName(joint->ChildName());
            ASSERT_NE(link, nullptr) << place.name;
            EXPECT_GT(link->RawPose().X() * place.forward, 0.0) << place.name;
            EXPECT_GT(link->RawPose().Y() * place.left, 0.0) << place.name;
        }
    }

    TEST_F(GazeboModelTest, EachRotorTurnsTheRightWay)
    {
        for (std::size_t rotor = 0; rotor < MOTORS; ++rotor)
        {
            const RotorPlace &place = ROTORS.at(rotor);
            const sdf::ElementPtr motor = motorOf(rotor);
            ASSERT_NE(motor, nullptr) << place.name;
            EXPECT_EQ(motor->Get<std::string>("turningDirection"), place.direction) << place.name;
        }
    }

    TEST_F(GazeboModelTest, TheWayOfEachRotorIsSeenFromAbove)
    {
        for (std::size_t rotor = 0; rotor < MOTORS; ++rotor)
        {
            const sdf::Joint *joint = jointOf(rotor);
            ASSERT_NE(joint, nullptr) << rotor;
            // Gazebo turns a rotor around this axis: one that points down would swap the ways.
            ASSERT_NE(joint->Axis(), nullptr) << rotor;
            EXPECT_EQ(joint->Axis()->Xyz(), gz::math::Vector3d::UnitZ) << rotor;
        }
    }

} // namespace
} // namespace quadrille::sim
