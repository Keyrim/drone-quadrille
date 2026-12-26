#pragma once

#include "gazebo/drone_sensors.hpp"
#include "gazebo/drone_state.hpp"
#include "gazebo/sticks_publisher.hpp"
#include "sim/models/sticks.hpp"
#include "sim/services/step_server.hpp"

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Types.hh>
#include <sdf/Element.hh>

#include <memory>
#include <optional>

namespace quadrille::sim
{

/**
 * @brief The plugin of a drone in Gazebo: the physics of each step waits for the answer of the
 *        program of the drone to the step before, and the rotors turn at the speeds it gives; the
 *        sticks of its pilot, which come in the same answer, are published to be shown
 *
 * With no program, the world runs and the sensors are published all the same.
 */
class LockstepPlugin final : public gz::sim::System,
                             public gz::sim::ISystemConfigure,
                             public gz::sim::ISystemConfigurePriority,
                             public gz::sim::ISystemPreUpdate,
                             public gz::sim::ISystemPostUpdate,
                             public gz::sim::ISystemReset
{
  public:
    /**
     * @brief Listen for the program of the drone; when the socket is refused, the world runs with
     *        no program, and the reason is logged
     * @param entity The model of the drone
     * @param sdf The element of the plugin, which has no parameter
     * @param ecm The entities of the world
     * @param events The events of the world, not used
     */
    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &events) override;

    /**
     * @brief Get the place of the plugin among those of a step
     * @return Before the motors, which so take the speeds in the same step
     */
    gz::sim::System::PriorityType ConfigurePriority() override;

    /**
     * @brief Wait for the answer of the program and turn the rotors, before the physics, then
     *        welcome a program that joins, and publish the sticks; paused or not
     * @param info The time of the step
     * @param ecm The entities of the world
     */
    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;

    /**
     * @brief Read the sensors and the exact state, and send them to the program, after the
     *        physics; nothing while paused
     * @param info The time of the step
     * @param ecm The entities of the world
     */
    void PostUpdate(const gz::sim::UpdateInfo &info,
                    const gz::sim::EntityComponentManager &ecm) override;

    /**
     * @brief End the link with the program when the world is reset: a new one may join
     * @param info The time after the reset
     * @param ecm The entities of the world, their commands gone
     */
    void Reset(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;

  private:
    /** @brief Make the sensors and the exact state when they are to be made */
    void makeSensors(gz::sim::EntityComponentManager &ecm);

    /** @brief Wait for the answer of the program, if it owes one, and do what it says */
    void takeAnswer(StepServer &server, gz::sim::EntityComponentManager &ecm);

    /** @brief Publish the sticks of the pilot, or why there are none */
    void publishSticks(const gz::sim::UpdateInfo &info);

    /** @return Whether the sensors and the exact state are made, to be read at each step */
    [[nodiscard]] bool canRead() const;

    /**
     * @brief Say that the program left, forget its sticks, and stop the rotors if it turned them
     * @param how How it left, the end of a sentence
     * @param ecm The entities of the world
     */
    void leave(const char *how, gz::sim::EntityComponentManager &ecm);

    gz::sim::Entity m_drone{gz::sim::kNullEntity}; ///< The model of the drone
    std::optional<StepServer> m_server;            ///< Made by Configure()
    DroneSensors m_sensors;
    std::optional<DroneSensors::MakeResult> m_sensorsMade; ///< Empty when the sensors are to be
                                                           ///< made: at the first step, and after
                                                           ///< a reset, across which a sensor
                                                           ///< would measure nothing
    DroneState m_state;
    std::optional<DroneState::MakeResult> m_stateMade; ///< Empty until the sensors are made, again
                                                       ///< after a reset, which takes away what the
                                                       ///< state asked of Gazebo
    bool m_turned{false}; ///< The motors keep speeds that the program gave
    SticksPublisher m_sticksPublisher;
    Sticks m_sticks; ///< Of the last answer of the program that has joined
};

} // namespace quadrille::sim
