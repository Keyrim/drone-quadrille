#include "sim/constants/gazebo_model.hpp"
#include "sim/models/sim_motors.hpp"
#include "sim/utilities/sim_motors_of.hpp"

#include <gtest/gtest.h>

#include <sdf/Element.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/Types.hh>

#include <cstddef>
#include <string>
#include <vector>

namespace quadrille::sim
{
namespace
{

    constexpr std::size_t MOTORS = 4; ///< The motors of the drone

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

} // namespace
} // namespace quadrille::sim
