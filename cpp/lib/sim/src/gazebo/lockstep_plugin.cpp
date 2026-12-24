#include "gazebo/lockstep_plugin.hpp"

#include "gazebo/drone_sensors.hpp"
#include "sim/constants/step_link.hpp"
#include "sim/models/step_answer.hpp"
#include "sim/models/step_frame.hpp"
#include "sim/services/abs_step_transport.hpp"
#include "sim/services/step_server.hpp"
#include "sim/services/udp_step_transport.hpp"
#include "sim/services/unix_step_transport.hpp"
#include "sim/types/step_frame_kind.hpp"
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
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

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

    std::vector<std::unique_ptr<AbsStepTransport>> transports;
    const auto add = [&transports, &drone](std::unique_ptr<AbsStepTransport> transport,
                                           const std::string &place) {
        const AbsStepTransport::ListenResult result = transport->listen();
        if (result == AbsStepTransport::ListenResult::OK)
        {
            transports.push_back(std::move(transport));
            return;
        }
        gzwarn << "Lockstep of [" << drone << "]: no program can join by " << place << ", "
               << (result == AbsStepTransport::ListenResult::TAKEN ? "taken by another program"
                                                                   : "refused by the system")
               << '\n';
    };
    add(std::make_unique<UnixStepTransport>(socket), "the Unix socket [" + socket + "]");
    add(std::make_unique<UdpStepTransport>(STEP_UDP_PORT),
        "the UDP port " + std::to_string(STEP_UDP_PORT));
    if (transports.empty())
    {
        gzerr << "Lockstep of [" << drone << "]: no program can join" << '\n';
    }
    m_server.emplace(std::move(transports));
}

gz::sim::System::PriorityType LockstepPlugin::ConfigurePriority()
{
    return gz::sim::systems::kPrePhysicsPriority;
}

void LockstepPlugin::PreUpdate(const gz::sim::UpdateInfo &info,
                               gz::sim::EntityComponentManager &ecm)
{
    if (!m_sensorsMade)
    {
        m_sensorsMade = m_sensors.make(m_drone, ecm);
    }
    if (!m_server || m_sensorsMade != DroneSensors::MakeResult::OK)
    {
        return;
    }
    StepServer &server = *m_server;
    StepAnswer answer;
    switch (server.waitForAnswer(answer))
    {
        case StepServer::Wait::NOTHING:
            break;
        case StepServer::Wait::ANSWERED:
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
    server.greet(info.simTime, stepOf(ecm));
}

void LockstepPlugin::PostUpdate(const gz::sim::UpdateInfo &info,
                                const gz::sim::EntityComponentManager &ecm)
{
    if (info.paused || !m_server || m_sensorsMade != DroneSensors::MakeResult::OK)
    {
        return;
    }
    StepFrame frame{.timeNs = info.simTime.count()};
    // With no sample, no frame: the program sees in the times that one is missing.
    if (m_sensors.read(info.simTime, ecm, frame) == DroneSensors::ReadResult::OK)
    {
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
    m_turned = false;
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
}

} // namespace quadrille::sim

GZ_ADD_PLUGIN(quadrille::sim::LockstepPlugin,
              gz::sim::System,
              quadrille::sim::LockstepPlugin::ISystemConfigure,
              quadrille::sim::LockstepPlugin::ISystemConfigurePriority,
              quadrille::sim::LockstepPlugin::ISystemPreUpdate,
              quadrille::sim::LockstepPlugin::ISystemPostUpdate,
              quadrille::sim::LockstepPlugin::ISystemReset)
