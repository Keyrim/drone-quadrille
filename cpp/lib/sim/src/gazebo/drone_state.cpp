#include "gazebo/drone_state.hpp"

#include "gazebo/vector_of.hpp"
#include "sim/models/exact_state.hpp"

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/Imu.hh>
#include <gz/sim/components/LinearVelocity.hh>

#include <algorithm>

namespace quadrille::sim
{

namespace components = gz::sim::components;
using gz::math::Vector3d;
using gz::sim::Entity;
using gz::sim::EntityComponentManager;

DroneState::MakeResult DroneState::make(Entity model, EntityComponentManager &ecm)
{
    const auto entities = ecm.Descendants(model);
    const auto imu = std::ranges::find_if(entities, [&ecm](Entity entity) {
        return ecm.EntityHasComponentType(entity, components::Imu::typeId);
    });
    const gz::sim::Link link{imu == entities.end() ? gz::sim::kNullEntity : ecm.ParentEntity(*imu)};
    if (!link.Valid(ecm))
    {
        gzerr << "Lockstep of [" << gz::sim::Model{model}.Name(ecm)
              << "]: the model has no link that holds an IMU, so no program can join" << '\n';
        return MakeResult::NO_LINK;
    }
    gz::sim::enableComponent<components::WorldLinearVelocity>(ecm, *imu);
    m_link = link.Entity();
    m_imu = *imu;
    return MakeResult::OK;
}

ExactState DroneState::read(const EntityComponentManager &ecm) const
{
    const gz::math::Pose3d pose = worldPose(m_link, ecm);
    const Vector3d rate =
        ecm.ComponentData<components::AngularVelocity>(m_imu).value_or(Vector3d::Zero);
    const Vector3d velocity =
        ecm.ComponentData<components::WorldLinearVelocity>(m_imu).value_or(Vector3d::Zero);
    return {.orientation = {static_cast<float>(pose.Rot().W()),
                            static_cast<float>(pose.Rot().X()),
                            static_cast<float>(pose.Rot().Y()),
                            static_cast<float>(pose.Rot().Z())},
            .angularRate = vectorOf(rate),
            .position = vectorOf(pose.Pos()),
            .velocity = vectorOf(velocity)};
}

} // namespace quadrille::sim
