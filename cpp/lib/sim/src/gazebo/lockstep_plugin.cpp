#include "gazebo/lockstep_plugin.hpp"

#include "gazebo/drone_sensors.hpp"
#include "gazebo/drone_state.hpp"
#include "gazebo/sticks_publisher.hpp"
#include "sim/constants/step_link.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/models/sticks.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_server.hpp"
#include "sim/services/unix_step_transport.hpp"
#include "sim/types/step_frame_kind.hpp"
#include "sim/types/sticks_state.hpp"
#include "sim/utilities/step_socket_name.hpp"

#include <gz/common/Console.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Types.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/Physics.hh>
#include <sdf/Element.hh>

#include <array>
#include <cerrno>
#include <chrono>
#include <memory>
#include <string>
#include <system_error>
#include <utility>

namespace quadrille::sim
{

namespace
{

    /**
     * @brief Get the length of a step of the physics, paused or not: UpdateInfo gives 0 while
     *        paused
     * @param ecm The entities of the world
     * @return The length; 0 when the world has no physics
     */
    std::chrono::nanoseconds stepOf(const gz::sim::EntityComponentManager &ecm)
    {
        const auto *physics =
            ecm.Component<gz::sim::components::Physics>(gz::sim::worldEntity(ecm));
        return physics == nullptr
                   ? std::chrono::nanoseconds::zero()
                   : std::chrono::round<std::chrono::nanoseconds>(
                         std::chrono::duration<double>{physics->Data().MaxStepSize()});
    }

    /**
     * @brief Give speeds to the motors of a drone, which keep them until the next ones
     * @param drone The model of the drone
     * @param speeds Of the rotors, in rad/s
     * @param ecm The entities of the world
     */
    void turnRotors(gz::sim::Entity drone,
                    const std::array<double, ROTORS> &speeds,
                    gz::sim::EntityComponentManager &ecm)
    {
        gz::msgs::Actuators command;
        command.mutable_velocity()->Assign(speeds.begin(), speeds.end());
        ecm.SetComponentData<gz::sim::components::Actuators>(drone, command);
    }

} // namespace

void LockstepPlugin::Configure(const gz::sim::Entity &entity,
                               const std::shared_ptr<const sdf::Element> & /*sdf*/,
                               gz::sim::EntityComponentManager &ecm,
                               gz::sim::EventManager & /*events*/)
{
    m_drone = entity;
    const std::string drone = gz::sim::Model{entity}.Name(ecm);
    const std::string socket = stepSocketNameOf(drone);

    auto transport = std::make_unique<UnixStepTransport>(socket);
    const AbsStepTransport::ListenResult result = transport->listen();
    if (result != AbsStepTransport::ListenResult::OK)
    {
        const std::string reason = result == AbsStepTransport::ListenResult::TAKEN
                                       ? "another Gazebo has it"
                                       : std::generic_category().message(errno);
        gzerr << "Lockstep of [" << drone << "]: no program can join by the Unix socket [" << socket
              << "]: " << reason << '\n';
    }
    // Made all the same: without a server, no sensor is read nor published.
    m_server.emplace(std::move(transport));
    // Without its topic, the sticks are not shown, and nothing else changes.
    static_cast<void>(m_sticksPublisher.start(drone));
}

gz::sim::System::PriorityType LockstepPlugin::ConfigurePriority()
{
    return gz::sim::systems::kPrePhysicsPriority;
}

void LockstepPlugin::PreUpdate(const gz::sim::UpdateInfo &info,
                               gz::sim::EntityComponentManager &ecm)
{
    makeSensors(ecm);
    if (m_server && canRead())
    {
        StepServer &server = *m_server;
        takeAnswer(server, ecm);
        server.greet(info.simTime, stepOf(ecm));
    }
    publishSticks(info);
}

void LockstepPlugin::PostUpdate(const gz::sim::UpdateInfo &info,
                                const gz::sim::EntityComponentManager &ecm)
{
    if (info.paused || !m_server || !canRead())
    {
        return;
    }
    StepFrame frame{.timeNs = info.simTime.count()};
    // With no sample, no frame: the program sees in the times that one is missing.
    if (m_sensors.read(info.simTime, ecm, frame) == DroneSensors::ReadResult::OK)
    {
        frame.exact = m_state.read(ecm);
        m_server->sendStep(frame);
    }
}

void LockstepPlugin::Reset(const gz::sim::UpdateInfo & /*info*/,
                           gz::sim::EntityComponentManager & /*ecm*/)
{
    if (m_server)
    {
        m_server->end(StepFrameKind::WORLD_RESET);
    }
    m_sensorsMade.reset();
    m_stateMade.reset();
    m_turned = false;
    m_sticks = {};
}

void LockstepPlugin::makeSensors(gz::sim::EntityComponentManager &ecm)
{
    if (m_sensorsMade)
    {
        return;
    }
    m_sensorsMade = m_sensors.make(m_drone, ecm);
    if (m_sensorsMade == DroneSensors::MakeResult::OK)
    {
        m_stateMade = m_state.make(m_drone, ecm);
    }
}

void LockstepPlugin::takeAnswer(StepServer &server, gz::sim::EntityComponentManager &ecm)
{
    StepAnswer answer;
    switch (server.waitForAnswer(answer))
    {
        case StepServer::Wait::NOTHING:
            break;
        case StepServer::Wait::ANSWERED:
            m_sticks = answer.sticks;
            if (answer.hasSpeeds)
            {
                turnRotors(m_drone, answer.speeds, ecm);
                m_turned = true;
            }
            break;
        case StepServer::Wait::LEFT:
            leave("left", ecm);
            break;
        case StepServer::Wait::TOO_LATE:
            leave("did not answer in time", ecm);
            break;
    }
}

void LockstepPlugin::publishSticks(const gz::sim::UpdateInfo &info)
{
    Sticks sticks = m_sticks;
    if (!m_server || !m_server->hasDrone())
    {
        sticks = {.state = SticksState::NO_DRONE};
    }
    else if (info.paused)
    {
        // The drone is asked nothing: its last sticks would look like those of now.
        sticks = {.state = SticksState::PAUSED};
    }
    m_sticksPublisher.offer(sticks, info.simTime);
}

bool LockstepPlugin::canRead() const
{
    return m_sensorsMade == DroneSensors::MakeResult::OK &&
           m_stateMade == DroneState::MakeResult::OK;
}

void LockstepPlugin::leave(const char *how, gz::sim::EntityComponentManager &ecm)
{
    gzmsg << "Lockstep of [" << gz::sim::Model{m_drone}.Name(ecm) << "]: the program " << how
          << (m_turned ? ", the rotors are stopped" : "") << '\n';
    if (m_turned)
    {
        turnRotors(m_drone, {}, ecm);
        m_turned = false;
    }
    m_sticks = {};
}

} // namespace quadrille::sim

GZ_ADD_PLUGIN(quadrille::sim::LockstepPlugin,
              gz::sim::System,
              quadrille::sim::LockstepPlugin::ISystemConfigure,
              quadrille::sim::LockstepPlugin::ISystemConfigurePriority,
              quadrille::sim::LockstepPlugin::ISystemPreUpdate,
              quadrille::sim::LockstepPlugin::ISystemPostUpdate,
              quadrille::sim::LockstepPlugin::ISystemReset)
