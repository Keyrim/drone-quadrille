#include "sim/constants/gazebo_model.hpp"
#include "sim/models/sim_motors.hpp"
#include "sim/utilities/sim_motors_of.hpp"

#include <gtest/gtest.h>

#include <gz/math/Angle.hh>
#include <gz/math/Inertial.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <sdf/Camera.hh>
#include <sdf/Element.hh>
#include <sdf/Joint.hh>
#include <sdf/JointAxis.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>
#include <sdf/Sensor.hh>
#include <sdf/Types.hh>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace quadrille::sim
{
namespace
{

    constexpr std::size_t MOTORS = 4; ///< The motors of the drone

    // The figures of the design (docs/architecture/components/sim.md): a typical 5-inch.
    constexpr double MASS = 0.70;                                    ///< In kg, rotors included
    constexpr std::array<double, 3> INERTIA{0.0018, 0.0022, 0.0036}; ///< X, Y, Z, in kg.m2
    constexpr double INERTIA_TOLERANCE = 0.02;                       ///< Of each, as a share of it
    constexpr double ARM = 0.0795;       ///< From the centre to a motor, along X and along Y, in m
    constexpr double MOST_THRUST = 12.0; ///< Of a motor, in N

    constexpr double CAMERA_VIEW = 115.0;   ///< Of the onboard camera, across, in degrees
    constexpr double CAMERA_PITCH = -25.0;  ///< Of the onboard camera, in degrees: it looks up
    constexpr double ANGLE_TOLERANCE = 0.1; ///< Of the two above, in degrees

    /** @brief The figures of each motor, by the name of their element in its plugin */
    constexpr std::array<std::pair<const char *, double>, 5> MOTOR_FIGURES{{
        {"momentConstant", 0.013},
        {"timeConstantUp", 0.020},
        {"timeConstantDown", 0.030},
        {"rotorDragCoefficient", 8.06428e-05},
        {"rollingMomentCoefficient", 1e-06},
    }};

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

    /** @brief The model of the drone, the SDF that holds its motors (gazebo/quad/) */
    class GazeboModelTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            const sdf::Errors errors = m_root.Load(QUADRILLE_QUAD_SDF);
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
            // Brought to the front left by its signs: the side and the distance in one.
            EXPECT_NEAR(link->RawPose().X() * place.forward, ARM, 1e-6) << place.name;
            EXPECT_NEAR(link->RawPose().Y() * place.left, ARM, 1e-6) << place.name;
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

    TEST_F(GazeboModelTest, WeighsAsTheDesign)
    {
        gz::math::Inertiald whole;
        for (std::uint64_t index = 0; index < m_root.Model()->LinkCount(); ++index)
        {
            gz::math::Inertiald inertial;
            const sdf::Errors errors =
                m_root.Model()->LinkByIndex(index)->ResolveInertial(inertial, "__model__");
            ASSERT_TRUE(errors.empty()) << errors.front().Message();
            whole += inertial;
        }

        EXPECT_NEAR(whole.MassMatrix().Mass(), MASS, 0.001);
        // About the centre of mass, along the axes of the model.
        EXPECT_NEAR(whole.Moi()(0, 0), INERTIA[0], INERTIA_TOLERANCE * INERTIA[0]);
        EXPECT_NEAR(whole.Moi()(1, 1), INERTIA[1], INERTIA_TOLERANCE * INERTIA[1]);
        EXPECT_NEAR(whole.Moi()(2, 2), INERTIA[2], INERTIA_TOLERANCE * INERTIA[2]);
    }

    TEST_F(GazeboModelTest, EachMotorGivesTwelveNewtons)
    {
        for (const sdf::ElementPtr &motor : m_motors)
        {
            EXPECT_NEAR(motor->Get<double>("motorConstant") * MOST_ROTOR_SPEED * MOST_ROTOR_SPEED,
                        MOST_THRUST,
                        0.02);
        }
    }

    TEST_F(GazeboModelTest, EachMotorIsThatOfTheDesign)
    {
        for (const sdf::ElementPtr &motor : m_motors)
        {
            for (const auto &[figure, value] : MOTOR_FIGURES)
            {
                EXPECT_DOUBLE_EQ(motor->Get<double>(figure), value) << figure;
            }
        }
    }

    TEST_F(GazeboModelTest, TheOnboardCameraIsThatOfTheDesign)
    {
        const sdf::Link *body = m_root.Model()->LinkByName("body");
        ASSERT_NE(body, nullptr);
        const sdf::Sensor *sensor = body->SensorByName("fpv");
        ASSERT_NE(sensor, nullptr);
        ASSERT_EQ(sensor->Type(), sdf::SensorType::CAMERA);
        const sdf::Camera *camera = sensor->CameraSensor();
        ASSERT_NE(camera, nullptr);

        EXPECT_EQ(sensor->Topic(), "/quad/fpv");
        EXPECT_DOUBLE_EQ(sensor->UpdateRate(), 60.0);
        EXPECT_EQ(camera->ImageWidth(), 1280U);
        EXPECT_EQ(camera->ImageHeight(), 720U);
        EXPECT_NEAR(camera->HorizontalFov().Degree(), CAMERA_VIEW, ANGLE_TOLERANCE);
        // At the front of the body, and tilted up.
        EXPECT_GT(sensor->RawPose().X(), 0.0);
        EXPECT_NEAR(gz::math::Angle(sensor->RawPose().Pitch()).Degree(),
                    CAMERA_PITCH,
                    ANGLE_TOLERANCE);
    }

} // namespace
} // namespace quadrille::sim
