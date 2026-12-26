#include "gazebo/pressure_at.hpp"
#include "gazebo/sticks_message.hpp"
#include "sim/constants/gazebo_model.hpp"
#include "sim/constants/sim_timings.hpp"
#include "sim/constants/step_link.hpp"
#include "sim/models/exact_state.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/models/step_hello.hpp"
#include "sim/models/step_welcome.hpp"
#include "sim/models/sticks.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_channel.hpp"
#include "sim/services/unix_step_transport.hpp"
#include "sim/types/join_result.hpp"
#include "sim/types/step_frame_kind.hpp"
#include "sim/types/sticks_state.hpp"
#include "sim/utilities/step_socket_name.hpp"

#include <gtest/gtest.h>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/header.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/joy.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Types.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/AirPressureSensor.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

#include <stdlib.h> // NOLINT(*-deprecated-headers): setenv() comes from it
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using namespace std::chrono_literals;

    /** @brief The longest a test waits for what must come, in real time */
    constexpr std::chrono::seconds PATIENCE{2};

    /** @brief The length of a step of the world */
    constexpr std::chrono::nanoseconds STEP{IMU_PERIOD};

    /** @brief What the accelerometer of a drone at rest measures along Z, in m/s² */
    constexpr double GRAVITY = 9.8;

    /** @brief The steps after which the drone is at rest on the ground */
    constexpr std::size_t FALL = 200;

    /** @brief The frames of a drone that measures at rest */
    constexpr std::size_t FALL_AND_REST = FALL + 20;

    /** @brief The steps from a field of the compass to the next, at the rate of the model */
    constexpr std::size_t FIELD_STEPS = 14;

    /** @brief The steps from a pressure of the barometer to the next, at the rate of the model */
    constexpr std::size_t PRESSURE_STEPS = 20;

    /** @brief The steps after which a reset asked is done: Gazebo may end a step before it */
    constexpr std::size_t STEPS_TO_RESET = 3;

    /** @brief A speed of the rotors at which the drone stays on the ground, in rad/s */
    constexpr double SPEED = 400.0;

    /** @brief A speed of the first rotor that tips the drone over when the others stand still, in
     *         rad/s: it hovers at about 1060 on the four */
    constexpr double TILT_SPEED = 1500.0;

    /** @brief The name of the drone in the world */
    const std::string DRONE{"quad"};

    /** @brief The topic of the IMU, the default one of Gazebo */
    const std::string IMU_TOPIC{"/world/test/model/quad/link/body/sensor/imu/imu"};

    /** @brief The topic of the barometer, the default one of Gazebo */
    const std::string BAROMETER_TOPIC{
        "/world/test/model/quad/link/body/sensor/barometer/air_pressure"};

    /** @brief The topic of the sticks of the pilot */
    const std::string STICKS_TOPIC{"/quad/sticks"};

    /** @brief The sticks of a pilot */
    constexpr Sticks STICKS{.state = SticksState::RECEIVING,
                            .roll = 0.4F,
                            .pitch = 0.32F,
                            .yaw = -0.12F,
                            .throttle = 0.14F};

    /** @brief The world flight of gazebo/ without its window, as fast as it can: the drone falls a
     *         few centimetres at most */
    const std::string WORLD{R"(<?xml version="1.0"?>
        <sdf version="1.12">
          <world name="test">
            <gravity>0 0 -9.8</gravity>
            <magnetic_field>0 2.1e-5 -4.2e-5</magnetic_field>
            <physics name="step" type="ignored">
              <max_step_size>0.001</max_step_size>
              <real_time_factor>0</real_time_factor>
            </physics>
            <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
            <model name="ground">
              <static>true</static>
              <link name="ground">
                <collision name="collision">
                  <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
                </collision>
              </link>
            </model>
            <include>
              <uri>model://quad</uri>
              <pose>0 0 0.06 0 0 0</pose>
            </include>
          </world>
        </sdf>)"};

    /** @brief A world where the drone names the plugin and has only the sensors given, in SDF */
    std::string worldWith(const std::string &sensors)
    {
        return R"(<?xml version="1.0"?>
            <sdf version="1.12">
              <world name="test">
                <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
                <model name="quad">
                  <link name="body">)" +
               sensors + R"(</link>
                  <plugin filename="quadrille-sim-plugin" name="quadrille::sim::LockstepPlugin"/>
                </model>
              </world>
            </sdf>)";
    }

    /** @brief What a program does of a step: it may complete the answer, whose number is set */
    using Program = std::function<void(const StepFrame &, StepAnswer &)>;

    /** @brief A program that gives no speeds */
    void giveNoSpeeds(const StepFrame & /*frame*/, StepAnswer & /*answer*/)
    {
    }

    /** @brief A program that turns the four rotors at SPEED */
    void turnTheRotors(const StepFrame & /*frame*/, StepAnswer &answer)
    {
        answer.hasSpeeds = true;
        answer.speeds.fill(SPEED);
    }

    /** @brief A program that turns the first rotor alone, at TILT_SPEED */
    void tilt(const StepFrame & /*frame*/, StepAnswer &answer)
    {
        answer.hasSpeeds = true;
        answer.speeds = {TILT_SPEED, 0.0, 0.0, 0.0};
    }

    /** @brief A program that gives STICKS */
    void giveSticks(const StepFrame & /*frame*/, StepAnswer &answer)
    {
        answer.sticks = STICKS;
    }

    /** @brief The program of a drone, in a thread: it joins, answers some frames, then leaves */
    class Drone final
    {
      public:
        /**
         * @brief Connect to Gazebo and say hello: the next step welcomes the drone
         * @param frames The count of the frames after which it leaves; it leaves before when the
         *        link ends
         * @param program What it does of each step
         */
        explicit Drone(std::size_t frames, Program program = giveNoSpeeds)
            : m_program(std::move(program))
        {
            UnixStepTransport transport{stepSocketNameOf(DRONE)};
            std::unique_ptr<StepChannel> channel;
            EXPECT_EQ(transport.connect(channel), AbsStepTransport::ConnectResult::OK);
            if (channel)
            {
                EXPECT_EQ(channel->send(StepHello{}), StepChannel::SendResult::OK);
                m_thread =
                    std::thread{[this, frames, held = std::move(channel)] { run(*held, frames); }};
            }
        }

        /** @brief Wait until the program leaves */
        ~Drone()
        {
            wait();
        }

        Drone(const Drone &) = delete;
        Drone &operator=(const Drone &) = delete;
        Drone(Drone &&) = delete;
        Drone &operator=(Drone &&) = delete;

        /** @return The answer of Gazebo to the hello, once the program left */
        const StepWelcome &welcome()
        {
            wait();
            return m_welcome;
        }

        /** @return The frames received, once the program left */
        const std::vector<StepFrame> &frames()
        {
            wait();
            return m_frames;
        }

      private:
        /** @brief The thread: each wait has a limit, so that it ends when Gazebo says nothing */
        void run(StepChannel &channel, std::size_t frames)
        {
            ASSERT_EQ(channel.receive(m_welcome, PATIENCE), StepChannel::ReceiveResult::OK);
            while (m_frames.size() < frames)
            {
                StepFrame frame;
                ASSERT_EQ(channel.receive(frame, PATIENCE), StepChannel::ReceiveResult::OK);
                m_frames.push_back(frame);
                if (frame.kind != StepFrameKind::STEP)
                {
                    return;
                }
                StepAnswer answer{.number = frame.number};
                m_program(frame, answer);
                ASSERT_EQ(channel.send(answer), StepChannel::SendResult::OK);
            }
        }

        void wait()
        {
            if (m_thread.joinable())
            {
                m_thread.join();
            }
        }

        const Program m_program;
        StepWelcome m_welcome{.result = JoinResult::BUSY};
        std::vector<StepFrame> m_frames;
        std::thread m_thread;
    };

    /** @brief The messages of a topic, by their simulated time in ns */
    template <typename TMessage>
    class Listener final
    {
      public:
        /** @brief Listen to a topic */
        explicit Listener(const std::string &topic)
        {
            EXPECT_TRUE(m_node.Subscribe(topic, m_keep));
        }

        /** @return The messages, once there are as many as expected or after PATIENCE */
        std::map<std::int64_t, TMessage> messages(std::size_t expected)
        {
            std::unique_lock lock{m_mutex};
            m_came.wait_for(lock, PATIENCE, [this, expected] {
                return m_messages.size() >= expected;
            });
            return m_messages;
        }

      private:
        std::mutex m_mutex;
        std::condition_variable m_came;
        std::map<std::int64_t, TMessage> m_messages;
        const std::function<void(const TMessage &)> m_keep{[this](const TMessage &message) {
            const auto &stamp = message.header().stamp();
            const std::scoped_lock lock{m_mutex};
            m_messages[std::chrono::nanoseconds{std::chrono::seconds{stamp.sec()}}.count() +
                       stamp.nsec()] = message;
            m_came.notify_one();
        }};
        gz::transport::Node m_node; ///< The last: it calls m_keep until it is destroyed
    };

    /** @brief The sticks published, in the order they come */
    class SticksListener final
    {
      public:
        /** @brief Listen to their topic */
        SticksListener()
        {
            EXPECT_TRUE(m_node.Subscribe(STICKS_TOPIC, m_keep));
        }

        /**
         * @brief Wait until the last sticks published are the ones expected, PATIENCE at most
         * @return The last ones; NO_DRONE when none came
         */
        Sticks last(const Sticks &expected)
        {
            std::unique_lock lock{m_mutex};
            m_came.wait_for(lock, PATIENCE, [this, &expected] {
                return !m_sticks.empty() && m_sticks.back() == expected;
            });
            return m_sticks.empty() ? Sticks{.state = SticksState::NO_DRONE} : m_sticks.back();
        }

        /** @return All those that came so far */
        std::vector<Sticks> all()
        {
            const std::scoped_lock lock{m_mutex};
            return m_sticks;
        }

        /** @brief Forget those that came so far */
        void clear()
        {
            const std::scoped_lock lock{m_mutex};
            m_sticks.clear();
        }

      private:
        std::mutex m_mutex;
        std::condition_variable m_came;
        std::vector<Sticks> m_sticks;
        const std::function<void(const gz::msgs::Joy &)> m_keep{
            [this](const gz::msgs::Joy &message) {
                const std::scoped_lock lock{m_mutex};
                m_sticks.push_back(sticksOf(message));
                m_came.notify_one();
            }};
        gz::transport::Node m_node; ///< The last: it calls m_keep until it is destroyed
    };

    /** @brief The sticks of a state that has none */
    constexpr Sticks sticksOfState(SticksState state)
    {
        return {.state = state};
    }

    /**
     * @brief Get the configuration of a server of Gazebo that finds the drone and its plugin, and
     *        that no other hears
     * @param world The SDF of its world
     */
    gz::sim::ServerConfig configOf(const std::string &world)
    {
        // setenv() races with a getenv() of another thread only: Gazebo has not started.
        // NOLINTBEGIN(concurrency-mt-unsafe)
        const std::string partition = "quadrille-lockstep-test-" + std::to_string(::getpid());
        EXPECT_EQ(::setenv("GZ_PARTITION", partition.c_str(), 1), 0);
        EXPECT_EQ(::setenv("GZ_SIM_RESOURCE_PATH", QUADRILLE_GAZEBO_MODELS, 1), 0);
        EXPECT_EQ(::setenv("GZ_SIM_SYSTEM_PLUGIN_PATH", QUADRILLE_SIM_PLUGIN_DIR, 1), 0);
        // NOLINTEND(concurrency-mt-unsafe)
        gz::sim::ServerConfig config;
        EXPECT_TRUE(config.SetSdfString(world));
        return config;
    }

    /** @brief The world after a step */
    struct Seen
    {
        std::int64_t timeNs{0};       ///< The simulated time, in ns
        double rotorSpeed{0.0};       ///< Of the first rotor, in rad/s
        double altitude{0.0};         ///< Of the barometer, in m
        gz::math::Pose3d pose;        ///< Of the body of the drone, in the world
        std::vector<double> commands; ///< The speeds asked of the motors; empty when none
    };

    /** @brief Expect of the last frames of a drone at rest what its sensors give: the gravity, a
     *         field and a pressure at their rates */
    void expectMeasuresAtRest(std::span<const StepFrame> frames)
    {
        const std::span<const StepFrame> atRest = frames.subspan(FALL);
        const double sum = std::accumulate(atRest.begin(),
                                           atRest.end(),
                                           0.0,
                                           [](double before, const StepFrame &frame) {
                                               return before + frame.acceleration.at(2);
                                           });
        EXPECT_NEAR(sum / static_cast<double>(atRest.size()), GRAVITY, 0.3);

        constexpr std::size_t TIMES = 10;
        EXPECT_EQ(std::ranges::count_if(frames.last(TIMES * FIELD_STEPS), &StepFrame::hasField),
                  TIMES);
        EXPECT_EQ(
            std::ranges::count_if(frames.last(TIMES * PRESSURE_STEPS), &StepFrame::hasPressure),
            TIMES);
    }

    /** @brief Expect the frames of a drone to be those of each step in a row, from the first of the
     *         world */
    void expectInARow(std::span<const StepFrame> frames)
    {
        std::uint64_t number = 0;
        for (const StepFrame &frame : frames)
        {
            EXPECT_EQ(frame.timeNs, (STEP * (number + 1)).count());
            EXPECT_EQ(frame.number, ++number);
        }
    }

    /** @brief Expect the vector of a frame to be that of a message */
    void expectSame(const std::array<float, 3> &vector, const gz::msgs::Vector3d &message)
    {
        EXPECT_FLOAT_EQ(vector.at(0), static_cast<float>(message.x()));
        EXPECT_FLOAT_EQ(vector.at(1), static_cast<float>(message.y()));
        EXPECT_FLOAT_EQ(vector.at(2), static_cast<float>(message.z()));
    }

    /** @brief Expect the sample of a frame to be that of a message, with no attitude */
    void expectSame(const StepFrame &frame, const gz::msgs::IMU &message)
    {
        expectSame(frame.angularRate, message.angular_velocity());
        expectSame(frame.acceleration, message.linear_acceleration());
        EXPECT_FALSE(message.has_orientation());
    }

    /** @brief Expect the exact speed of a drone that only fell since the start of the world: the
     *         one that the physics gives, not the zeros that come before it */
    void expectFalling(const StepFrame &frame)
    {
        const std::chrono::duration<double> time = std::chrono::nanoseconds{frame.timeNs};
        EXPECT_NEAR(frame.exact.velocity.at(2), -GRAVITY * time.count(), 1e-5);
    }

    /** @brief Expect an exact state to be at a pose of the world */
    void expectAt(const ExactState &exact, const gz::math::Pose3d &pose)
    {
        EXPECT_NEAR(exact.orientation.at(0), pose.Rot().W(), 1e-5);
        EXPECT_NEAR(exact.orientation.at(1), pose.Rot().X(), 1e-5);
        EXPECT_NEAR(exact.orientation.at(2), pose.Rot().Y(), 1e-5);
        EXPECT_NEAR(exact.orientation.at(3), pose.Rot().Z(), 1e-5);
        EXPECT_NEAR(exact.position.at(2), pose.Pos().Z(), 1e-5);
    }

    /** @brief Expect the exact speed of a frame to be the one that moved the drone from the state
     *         of the frame before, and its exact rate to be that of its IMU */
    void expectMoved(const StepFrame &frame, const ExactState &before)
    {
        const ExactState &exact = frame.exact;
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            EXPECT_NEAR((exact.position.at(axis) - before.position.at(axis)) / 0.001F,
                        exact.velocity.at(axis),
                        0.05);
            // The noise of the sensor is 0.003 rad/s, its bias 0.0035.
            EXPECT_NEAR(exact.angularRate.at(axis), frame.angularRate.at(axis), 0.03);
        }
    }

    /** @return The pressures of some frames, by their simulated time in ns */
    std::map<std::int64_t, float> pressuresOf(std::span<const StepFrame> frames)
    {
        std::map<std::int64_t, float> pressures;
        for (const StepFrame &frame : frames)
        {
            if (frame.hasPressure)
            {
                pressures[frame.timeNs] = frame.pressure;
            }
        }
        return pressures;
    }

    /** @brief A server of Gazebo in the test, on WORLD, and what each of its steps gave */
    class LockstepPluginTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            m_gazebo = std::make_unique<gz::sim::TestFixture>(configOf(WORLD));
            m_gazebo
                ->OnPreUpdate([this](const gz::sim::UpdateInfo & /*info*/,
                                     gz::sim::EntityComponentManager &ecm) { prepare(ecm); })
                .OnPostUpdate(
                    [this](const gz::sim::UpdateInfo &info,
                           const gz::sim::EntityComponentManager &ecm) { look(info, ecm); })
                .Finalize();
        }

        /** @brief Run steps of the physics, as fast as the drone answers */
        void run(std::uint64_t steps)
        {
            ASSERT_TRUE(server().Run(true, steps, false));
        }

        /** @brief Let the world turn a few times, paused */
        void pause()
        {
            constexpr int TURNS = 5;
            for (int turn = 0; turn < TURNS; ++turn)
            {
                ASSERT_TRUE(server().RunOnce(true));
            }
        }

        gz::sim::Server &server()
        {
            return *m_gazebo->Server();
        }

        /** @brief Ask speeds of the motors at the next step, as another system of Gazebo does */
        void commandAtNextStep(const std::vector<double> &speeds)
        {
            m_command = speeds;
        }

        /** @return What each step gave, in their order */
        [[nodiscard]] const std::vector<Seen> &seen() const
        {
            return m_seen;
        }

      private:
        /** @brief Find the drone, ask Gazebo for the speed of its rotor, and command its motors */
        void prepare(gz::sim::EntityComponentManager &ecm)
        {
            namespace components = gz::sim::components;
            m_drone = ecm.EntityByComponents(components::Name(DRONE), components::Model());
            m_rotor = gz::sim::Model{m_drone}.JointByName(ecm, "rotor_0_joint");
            m_body = gz::sim::Model{m_drone}.LinkByName(ecm, "body");
            const auto sensors = ecm.Descendants(m_drone);
            const auto barometer = std::ranges::find_if(sensors, [&ecm](gz::sim::Entity entity) {
                return ecm.EntityHasComponentType(entity, components::AirPressureSensor::typeId);
            });
            ASSERT_NE(barometer, sensors.end());
            m_barometer = *barometer;
            if (ecm.Component<components::JointVelocity>(m_rotor) == nullptr)
            {
                ecm.CreateComponent(m_rotor, components::JointVelocity());
            }
            if (!m_command.empty())
            {
                gz::msgs::Actuators command;
                command.mutable_velocity()->Assign(m_command.begin(), m_command.end());
                ecm.SetComponentData<components::Actuators>(m_drone, command);
                m_command.clear();
            }
        }

        /** @brief Keep what a step gave */
        void look(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm)
        {
            namespace components = gz::sim::components;
            Seen seen;
            seen.timeNs = info.simTime.count();
            seen.altitude = worldPose(m_barometer, ecm).Pos().Z();
            seen.pose = worldPose(m_body, ecm);
            const auto *speed = ecm.Component<components::JointVelocity>(m_rotor);
            if (speed != nullptr && !speed->Data().empty())
            {
                seen.rotorSpeed = speed->Data().front() * ROTOR_SPEED_SLOWDOWN;
            }
            if (const auto *command = ecm.Component<components::Actuators>(m_drone))
            {
                const auto &speeds = command->Data().velocity();
                seen.commands.assign(speeds.begin(), speeds.end());
            }
            m_seen.push_back(std::move(seen));
        }

        gz::sim::Entity m_drone{gz::sim::kNullEntity};
        gz::sim::Entity m_rotor{gz::sim::kNullEntity};
        gz::sim::Entity m_barometer{gz::sim::kNullEntity};
        gz::sim::Entity m_body{gz::sim::kNullEntity};
        std::vector<double> m_command; ///< Asked by commandAtNextStep(); empty when none
        std::vector<Seen> m_seen;
        std::unique_ptr<gz::sim::TestFixture> m_gazebo; ///< The last: its steps use the others
    };

    TEST_F(LockstepPluginTest, EachStepWaitsForTheAnswer)
    {
        constexpr std::size_t FRAMES = 100;
        Drone drone{FRAMES, [](const StepFrame & /*frame*/, StepAnswer & /*answer*/) {
                        std::this_thread::sleep_for(2ms);
                    }};
        const auto start = std::chrono::steady_clock::now();
        run(FRAMES + 1); // the last answer is waited for by the step after its frame
        EXPECT_GE(std::chrono::steady_clock::now() - start, FRAMES * 2ms);

        ASSERT_EQ(drone.frames().size(), FRAMES);
        expectInARow(drone.frames());
    }

    TEST_F(LockstepPluginTest, ACommandTurnsTheRotorsAtTheNextStep)
    {
        constexpr std::uint64_t COMMANDED = 5;
        Drone drone{COMMANDED + 1, [](const StepFrame &frame, StepAnswer &answer) {
                        if (frame.number == COMMANDED)
                        {
                            turnTheRotors(frame, answer);
                        }
                    }};
        run(COMMANDED + 1);
        ASSERT_EQ(drone.frames().size(), COMMANDED + 1);
        const Seen &commanded = seen().at(COMMANDED - 1);
        ASSERT_EQ(commanded.timeNs, drone.frames().at(COMMANDED - 1).timeNs);
        EXPECT_NEAR(commanded.rotorSpeed, 0.0, 0.1);
        EXPECT_GT(seen().at(COMMANDED).rotorSpeed, 1.0);
    }

    TEST_F(LockstepPluginTest, ADroneThatJoinsWhilePausedLearnsTheStep)
    {
        run(1);
        Drone drone{0};
        ASSERT_TRUE(server().RunOnce(true));
        EXPECT_EQ(drone.welcome().result, JoinResult::OK);
        EXPECT_EQ(drone.welcome().timeNs, STEP.count());
        EXPECT_EQ(drone.welcome().stepNs, STEP.count());
    }

    TEST_F(LockstepPluginTest, ADroneStaysJoinedThroughThePauses)
    {
        constexpr std::size_t FRAMES = 10;
        constexpr std::size_t BEFORE = 4;
        Drone drone{FRAMES};
        run(BEFORE);
        pause();
        run(1); // one step asked in the pause
        pause();
        run(FRAMES - BEFORE - 1);
        ASSERT_EQ(drone.frames().size(), FRAMES);
        expectInARow(drone.frames());
    }

    TEST_F(LockstepPluginTest, TheMeasuresAreThoseOfTheModel)
    {
        Drone drone{FALL_AND_REST};
        run(FALL_AND_REST);
        ASSERT_EQ(drone.frames().size(), FALL_AND_REST);
        expectMeasuresAtRest(drone.frames());
        for (std::size_t i = 0; i < FALL_AND_REST; ++i)
        {
            const StepFrame &frame = drone.frames().at(i);
            if (frame.hasField)
            {
                EXPECT_NEAR(frame.field.at(1), 21.0, 3.0);
            }
            if (frame.hasPressure)
            {
                EXPECT_NEAR(frame.pressure, pressureAt(seen().at(i).altitude), 10.0);
            }
        }
    }

    TEST_F(LockstepPluginTest, TheTopicsGiveTheSameValues)
    {
        constexpr std::size_t FRAMES = 100;
        Listener<gz::msgs::IMU> imu{IMU_TOPIC};
        Listener<gz::msgs::FluidPressure> barometer{BAROMETER_TOPIC};
        Drone drone{FRAMES};
        run(FRAMES);

        const auto samples = imu.messages(FRAMES);
        ASSERT_EQ(samples.size(), FRAMES);
        ASSERT_EQ(drone.frames().size(), FRAMES);
        for (const StepFrame &frame : drone.frames())
        {
            ASSERT_TRUE(samples.contains(frame.timeNs));
            expectSame(frame, samples.at(frame.timeNs));
        }
        const std::map<std::int64_t, float> pressures = pressuresOf(drone.frames());
        ASSERT_FALSE(pressures.empty());
        std::map<std::int64_t, float> heard;
        for (const auto &[time, message] : barometer.messages(pressures.size()))
        {
            heard[time] = static_cast<float>(message.pressure());
        }
        EXPECT_EQ(heard, pressures);
    }

    TEST_F(LockstepPluginTest, RunsWithNoDrone)
    {
        constexpr std::size_t STEPS = 100;
        Listener<gz::msgs::IMU> imu{IMU_TOPIC};
        run(STEPS);
        EXPECT_EQ(seen().size(), STEPS);
        EXPECT_EQ(imu.messages(STEPS).size(), STEPS);
    }

    TEST_F(LockstepPluginTest, ADroneThatLeavesStopsItsRotors)
    {
        constexpr std::size_t FRAMES = 200;
        constexpr std::size_t STEPS_WITHOUT = 2000;
        Drone drone{FRAMES, turnTheRotors};
        run(FRAMES);
        EXPECT_EQ(drone.frames().size(), FRAMES);
        EXPECT_NEAR(seen().back().rotorSpeed, SPEED, 1.0);
        run(STEPS_WITHOUT);
        EXPECT_EQ(seen().size(), FRAMES + STEPS_WITHOUT);
        EXPECT_NEAR(seen().back().rotorSpeed, 0.0, 1.0);
    }

    TEST_F(LockstepPluginTest, AnAnswerWithoutSpeedsLeavesTheMotorsAlone)
    {
        constexpr std::size_t FRAMES = 50;
        const std::vector<double> speeds(ROTORS, SPEED / 2);
        commandAtNextStep(speeds);
        Drone drone{FRAMES};
        run(FRAMES * 2); // the drone leaves halfway
        EXPECT_EQ(drone.frames().size(), FRAMES);
        EXPECT_TRUE(std::ranges::all_of(seen(), [&speeds](const Seen &each) {
            return each.commands == speeds;
        }));
    }

    TEST_F(LockstepPluginTest, AResetEndsTheLinkAndANewDroneJoins)
    {
        // Longer than what follows the reset: a sensor kept across it would give nothing.
        constexpr std::size_t STEPS_BEFORE = 300;
        Drone first{STEPS_BEFORE + STEPS_TO_RESET, turnTheRotors};
        run(STEPS_BEFORE);
        server().ResetAll();
        run(STEPS_TO_RESET);
        ASSERT_FALSE(first.frames().empty());
        EXPECT_EQ(first.frames().back().kind, StepFrameKind::WORLD_RESET);

        Drone second{FALL_AND_REST};
        run(FALL_AND_REST);
        EXPECT_EQ(second.welcome().result, JoinResult::OK);
        ASSERT_EQ(second.frames().size(), FALL_AND_REST);
        const StepFrame &start = second.frames().front();
        EXPECT_LE(start.timeNs, (STEP * (STEPS_TO_RESET + 1)).count());
        EXPECT_NE(start.acceleration.at(0), 0.0F); // the noise: a sample is never exactly 0
        expectMeasuresAtRest(second.frames());
        EXPECT_NEAR(seen().back().rotorSpeed, 0.0, 0.1);
    }

    TEST_F(LockstepPluginTest, TheExactStateIsThatOfTheWorld)
    {
        constexpr std::size_t FRAMES = 300;
        Drone drone{FRAMES, tilt};
        run(FRAMES);
        ASSERT_EQ(drone.frames().size(), FRAMES);
        expectFalling(drone.frames().front());
        float fastest = 0.0F;
        for (std::size_t i = 1; i < FRAMES; ++i)
        {
            const StepFrame &frame = drone.frames().at(i);
            expectAt(frame.exact, seen().at(i).pose);
            expectMoved(frame, drone.frames().at(i - 1).exact);
            for (const float rate : frame.exact.angularRate)
            {
                fastest = std::max(fastest, std::abs(rate));
            }
        }
        EXPECT_GT(fastest, 0.5F); // it did turn: the axes above were compared on something
    }

    TEST_F(LockstepPluginTest, TheExactSpeedIsRightAsTheDroneLands)
    {
        Drone drone{FALL};
        run(FALL);
        ASSERT_EQ(drone.frames().size(), FALL);
        float fastest = 0.0F;
        for (std::size_t i = 1; i < FALL; ++i)
        {
            const StepFrame &frame = drone.frames().at(i);
            expectMoved(frame, drone.frames().at(i - 1).exact);
            fastest = std::min(fastest, frame.exact.velocity.at(2));
        }
        // It did land, flat: stopped by the ground from the speed of its fall.
        EXPECT_LT(fastest, -0.7F);
        EXPECT_NEAR(drone.frames().back().exact.velocity.at(2), 0.0, 0.01);
    }

    TEST_F(LockstepPluginTest, TheExactStateComesAfterAReset)
    {
        constexpr std::size_t FRAMES = 5;
        Drone first{FRAMES};
        run(FRAMES);
        ASSERT_EQ(first.frames().size(), FRAMES);
        server().ResetAll();
        run(STEPS_TO_RESET);

        Drone second{FRAMES};
        run(FRAMES);
        ASSERT_EQ(second.frames().size(), FRAMES);
        std::ranges::for_each(second.frames(), expectFalling);
        EXPECT_NEAR(second.frames().back().exact.position.at(2),
                    seen().back().pose.Pos().Z(),
                    1e-5);
    }

    TEST_F(LockstepPluginTest, WithNoDroneTheSticksSaySo)
    {
        SticksListener sticks;
        run(1);
        ASSERT_EQ(sticks.last(sticksOfState(SticksState::NO_DRONE)),
                  sticksOfState(SticksState::NO_DRONE));
        EXPECT_FALSE(sticks.all().empty());
    }

    TEST_F(LockstepPluginTest, TheSticksOfAnAnswerArePublished)
    {
        constexpr std::size_t FRAMES = 10;
        SticksListener sticks;
        const Drone drone{FRAMES, giveSticks};
        run(FRAMES);
        ASSERT_EQ(sticks.last(STICKS), STICKS);
        // Before the first answer, nothing is known of the radio of the drone.
        EXPECT_EQ(sticks.all().front(), sticksOfState(SticksState::NO_RADIO));
    }

    TEST_F(LockstepPluginTest, ALostRadioIsPublished)
    {
        constexpr std::size_t FRAMES = 20;
        SticksListener sticks;
        const Drone drone{FRAMES, [](const StepFrame &frame, StepAnswer &answer) {
                              answer.sticks = frame.number < FRAMES / 2
                                                  ? STICKS
                                                  : sticksOfState(SticksState::LOST);
                          }};
        run(FRAMES);
        EXPECT_EQ(sticks.last(sticksOfState(SticksState::LOST)), sticksOfState(SticksState::LOST));
        const std::vector<Sticks> all = sticks.all();
        EXPECT_NE(std::ranges::find(all, STICKS), all.end());
    }

    TEST_F(LockstepPluginTest, APauseIsPublished)
    {
        constexpr std::size_t FRAMES = 20;
        SticksListener sticks;
        const Drone drone{FRAMES, giveSticks};
        run(FRAMES / 2);
        ASSERT_EQ(sticks.last(STICKS), STICKS);
        pause();
        EXPECT_EQ(sticks.last(sticksOfState(SticksState::PAUSED)),
                  sticksOfState(SticksState::PAUSED));
        run(FRAMES / 2);
        EXPECT_EQ(sticks.last(STICKS), STICKS);
    }

    TEST_F(LockstepPluginTest, TheStateIsRepeatedInAPause)
    {
        constexpr std::size_t SOME = 4;
        constexpr std::chrono::milliseconds PERIOD{50};
        const Drone drone{2, giveSticks};
        run(1);
        pause();
        // As a window opened once the world is paused: the state still comes.
        SticksListener sticks;
        const auto start = std::chrono::steady_clock::now();
        while (sticks.all().size() < SOME && std::chrono::steady_clock::now() < start + PATIENCE)
        {
            ASSERT_TRUE(server().RunOnce(true));
            std::this_thread::sleep_for(1ms);
        }
        const std::chrono::nanoseconds time = std::chrono::steady_clock::now() - start;
        const std::vector<Sticks> all = sticks.all();
        EXPECT_GE(all.size(), SOME);
        // Twenty times a second at most: between the first and the last, a period each.
        EXPECT_GE(time, (SOME - 2) * PERIOD);
        EXPECT_EQ(std::ranges::count(all, sticksOfState(SticksState::PAUSED)), all.size());
        run(1); // the last frame of the drone
    }

    TEST_F(LockstepPluginTest, ADroneThatLeavesTakesItsSticks)
    {
        constexpr std::size_t FRAMES = 20;
        SticksListener sticks;
        Drone drone{FRAMES, giveSticks};
        run(FRAMES);
        ASSERT_EQ(sticks.last(STICKS), STICKS);
        EXPECT_EQ(drone.frames().size(), FRAMES);
        run(2);
        EXPECT_EQ(sticks.last(sticksOfState(SticksState::NO_DRONE)),
                  sticksOfState(SticksState::NO_DRONE));
    }

    TEST_F(LockstepPluginTest, ANewDroneHasNoSticksYet)
    {
        constexpr std::size_t FRAMES = 20;
        SticksListener sticks;
        Drone first{FRAMES, giveSticks};
        run(FRAMES);
        ASSERT_EQ(sticks.last(STICKS), STICKS);
        EXPECT_EQ(first.frames().size(), FRAMES);
        run(1); // its frame does not leave: the first drone is gone, which the next step says
        // Long enough for the next step to publish sticks of the same state again.
        std::this_thread::sleep_for(100ms);
        sticks.clear();
        // It joins at that same step.
        const Drone second{FRAMES};
        run(FRAMES);
        EXPECT_EQ(sticks.last(sticksOfState(SticksState::NO_RADIO)),
                  sticksOfState(SticksState::NO_RADIO));
        const std::vector<Sticks> all = sticks.all();
        EXPECT_EQ(std::ranges::find(all, STICKS), all.end());
    }

    TEST_F(LockstepPluginTest, AResetTakesTheSticksAway)
    {
        constexpr std::size_t FRAMES = 20;
        SticksListener sticks;
        Drone first{FRAMES + STEPS_TO_RESET, giveSticks};
        run(FRAMES);
        ASSERT_EQ(sticks.last(STICKS), STICKS);
        server().ResetAll();
        run(STEPS_TO_RESET);
        EXPECT_EQ(first.frames().back().kind, StepFrameKind::WORLD_RESET);
        EXPECT_EQ(sticks.last(sticksOfState(SticksState::NO_DRONE)),
                  sticksOfState(SticksState::NO_DRONE));
        sticks.clear();

        const Drone second{FRAMES};
        run(FRAMES);
        EXPECT_EQ(sticks.last(sticksOfState(SticksState::NO_RADIO)),
                  sticksOfState(SticksState::NO_RADIO));
        const std::vector<Sticks> all = sticks.all();
        EXPECT_EQ(std::ranges::find(all, STICKS), all.end());
    }

    /**
     * @brief Expect a world whose drone cannot listen to run, its sensors published, and to say why
     * @param config The configuration of its server
     * @param reason What its errors must hold
     */
    void expectRunsAndSays(const gz::sim::ServerConfig &config, const std::string &reason)
    {
        constexpr std::size_t STEPS = 20;
        Listener<gz::msgs::IMU> imu{IMU_TOPIC};
        gz::common::Console::SetVerbosity(1); // the default one of Gazebo: the errors only
        testing::internal::CaptureStderr();
        gz::sim::Server gazebo{config};
        const bool hasRun = gazebo.Run(true, STEPS, false);
        const std::string errors = testing::internal::GetCapturedStderr();
        EXPECT_TRUE(hasRun);
        EXPECT_NE(errors.find("no program can join"), std::string::npos) << errors;
        EXPECT_NE(errors.find(reason), std::string::npos) << errors;
        EXPECT_EQ(imu.messages(STEPS).size(), STEPS);
    }

    TEST(LockstepPluginWithoutSocketTest, ANameTakenIsSaid)
    {
        const gz::sim::ServerConfig config = configOf(WORLD);
        UnixStepTransport other{stepSocketNameOf(DRONE)};
        ASSERT_EQ(other.listen(), AbsStepTransport::ListenResult::OK);
        expectRunsAndSays(config, "another Gazebo");
    }

    TEST(LockstepPluginWithoutSocketTest, ANameTooLongIsSaid)
    {
        const gz::sim::ServerConfig config = configOf(WORLD);
        // With the rest of the name, more than a socket takes.
        const std::string partition(100, 'x');
        // setenv() races with a getenv() of another thread only: no Gazebo runs before nor after.
        // NOLINTBEGIN(concurrency-mt-unsafe)
        ASSERT_EQ(::setenv("GZ_PARTITION", partition.c_str(), 1), 0);
        expectRunsAndSays(config, "File name too long");
        EXPECT_EQ(::unsetenv("GZ_PARTITION"), 0); // for the tests that follow
        // NOLINTEND(concurrency-mt-unsafe)
    }

    /** @brief Expect the program of a drone to get no answer, from a world that runs all the same
     */
    void expectNoDroneWelcomed(const std::string &world)
    {
        gz::common::Console::SetVerbosity(0); // the errors expected are not shown
        gz::sim::Server gazebo{configOf(world)};
        UnixStepTransport transport{stepSocketNameOf(DRONE)};
        std::unique_ptr<StepChannel> drone;
        ASSERT_EQ(transport.connect(drone), AbsStepTransport::ConnectResult::OK);
        ASSERT_EQ(drone->send(StepHello{}), StepChannel::SendResult::OK);
        EXPECT_TRUE(gazebo.Run(true, 2, false));
        StepWelcome welcome;
        EXPECT_EQ(drone->receive(welcome, 0ns), StepChannel::ReceiveResult::TIMEOUT);
    }

    TEST(LockstepPluginWithoutSensorsTest, WelcomesNoDrone)
    {
        expectNoDroneWelcomed(worldWith(""));
    }

    // No name of a topic can be made of "@".

    TEST(LockstepPluginWithoutSensorsTest, ARefusedImuWelcomesNoDrone)
    {
        expectNoDroneWelcomed(worldWith(R"(<sensor name="imu" type="imu"><topic>@</topic></sensor>
                         <sensor name="compass" type="magnetometer"/>
                         <sensor name="barometer" type="air_pressure"/>)"));
    }

    TEST(LockstepPluginWithoutSensorsTest, ARefusedBarometerWelcomesNoDrone)
    {
        expectNoDroneWelcomed(worldWith(R"(<sensor name="imu" type="imu"/>
                         <sensor name="compass" type="magnetometer"/>
                         <sensor name="barometer" type="air_pressure"><topic>@</topic></sensor>)"));
    }

} // namespace
} // namespace quadrille::sim
