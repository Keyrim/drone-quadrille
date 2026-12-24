#include "gazebo/drone_sensors.hpp"

#include "gazebo/barometer.hpp"
#include "sim/models/step_frame.hpp"

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/sensors/ImuSensor.hh>
#include <gz/sensors/MagnetometerSensor.hh>
#include <gz/sensors/Sensor.hh>
#include <gz/sensors/SensorFactory.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/AirPressureSensor.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/Imu.hh>
#include <gz/sim/components/LinearAcceleration.hh>
#include <gz/sim/components/Magnetometer.hh>
#include <sdf/Sensor.hh>

#include <array>
#include <chrono>
#include <exception>
#include <memory>
#include <optional>
#include <string>

namespace quadrille::sim
{

namespace
{

    namespace components = gz::sim::components;
    using gz::math::Vector3d;
    using gz::sim::Entity;
    using gz::sim::EntityComponentManager;
    using gz::sim::kNullEntity;

    constexpr double MICROTESLA_PER_TESLA = 1e6;

    /**
     * @brief Find the sensor of a type in a drone, and log it when there is none
     * @tparam TComponent What Gazebo gives to the sensors of this type
     * @param drone The entity of the drone
     * @param ecm The entities of the world
     * @param name The name of the type, for the log
     * @return The entity of the sensor, kNullEntity when there is none
     */
    template <typename TComponent>
    Entity find(Entity drone, const EntityComponentManager &ecm, const char *name)
    {
        for (const Entity entity : ecm.Descendants(drone))
        {
            if (ecm.EntityHasComponentType(entity, TComponent::typeId))
            {
                return entity;
            }
        }
        gzerr << "Lockstep of [" << gz::sim::Model{drone}.Name(ecm) << "]: the model has no "
              << name << ", so no program can join" << '\n';
        return kNullEntity;
    }

    /**
     * @brief Get the model of a sensor, with the name and the topic that Gazebo gives it by default
     * @tparam TComponent What Gazebo gives to the sensors of this type, which holds the model
     * @param entity The entity of the sensor
     * @param ecm The entities of the world
     * @param topic The end of the default topic
     */
    template <typename TComponent>
    sdf::Sensor modelOf(Entity entity, const EntityComponentManager &ecm, const std::string &topic)
    {
        sdf::Sensor model = ecm.Component<TComponent>(entity)->Data();
        if (model.Topic().empty())
        {
            model.SetTopic(scopedName(entity, ecm) + topic);
        }
        model.SetName(gz::sim::removeParentScope(scopedName(entity, ecm, "::", false), "::"));
        return model;
    }

    /**
     * @brief Make a sensor of Gazebo; the reason of a refusal is logged
     * @tparam TSensor The class of the sensor
     * @param model The model of the sensor, its name and its topic set
     * @return The sensor, null when it is refused
     */
    template <typename TSensor>
    std::unique_ptr<TSensor> makeSensor(const sdf::Sensor &model)
    {
        // A sensor makes a node of gz-transport, which may throw (CPP-5): turned into a refusal.
        try
        {
            return gz::sensors::SensorFactory{}.CreateSensor<TSensor>(model);
        }
        catch (const std::exception &error)
        {
            gzerr << "Sensor [" << model.Name() << "]: " << error.what() << '\n';
            return nullptr;
        }
    }

    /**
     * @brief Make a sensor of Gazebo measure and publish; the reason of an exception is logged
     * @param sensor The sensor, what surrounds it set
     * @param time The simulated time
     * @param forced Whether it measures at any time, or at the rate of its model
     * @return Whether it measured
     */
    bool update(gz::sensors::Sensor &sensor, std::chrono::steady_clock::duration time, bool forced)
    {
        // A sensor publishes by gz-transport, which may throw (CPP-5): turned into no measure.
        try
        {
            return sensor.Update(time, forced);
        }
        catch (const std::exception &error)
        {
            gzerr << "Sensor [" << sensor.Name() << "]: " << error.what() << '\n';
            return false;
        }
    }

    /** @brief A vector of Gazebo as one of a frame */
    std::array<float, 3> vectorOf(const Vector3d &vector)
    {
        return {static_cast<float>(vector.X()),
                static_cast<float>(vector.Y()),
                static_cast<float>(vector.Z())};
    }

} // namespace

DroneSensors::MakeResult DroneSensors::make(Entity model, const EntityComponentManager &ecm)
{
    m_imuEntity = find<components::Imu>(model, ecm, "IMU");
    m_compassEntity = find<components::Magnetometer>(model, ecm, "compass");
    m_barometerEntity = find<components::AirPressureSensor>(model, ecm, "barometer");
    if (m_imuEntity == kNullEntity || m_compassEntity == kNullEntity ||
        m_barometerEntity == kNullEntity)
    {
        return MakeResult::MISSING;
    }

    m_imu = makeSensor<gz::sensors::ImuSensor>(modelOf<components::Imu>(m_imuEntity, ecm, "/imu"));
    m_compass = makeSensor<gz::sensors::MagnetometerSensor>(
        modelOf<components::Magnetometer>(m_compassEntity, ecm, "/magnetometer"));
    const Barometer::LoadResult loaded = m_barometer.emplace().load(
        modelOf<components::AirPressureSensor>(m_barometerEntity, ecm, "/air_pressure"));
    if (!m_imu || !m_compass || loaded != Barometer::LoadResult::OK)
    {
        gzerr << "Lockstep of [" << gz::sim::Model{model}.Name(ecm)
              << "]: a sensor is refused, so no program can join" << '\n';
        return MakeResult::REFUSED;
    }

    const gz::sim::World world{gz::sim::worldEntity(ecm)};
    m_imu->SetOrientationEnabled(false); // The exact attitude is not for the drone.
    m_imu->SetGravity(world.Gravity(ecm).value_or(Vector3d::Zero));
    m_compass->SetWorldMagneticField(world.MagneticField(ecm).value_or(Vector3d::Zero));
    return MakeResult::OK;
}

bool DroneSensors::read(std::chrono::steady_clock::duration time,
                        const EntityComponentManager &ecm,
                        StepFrame &frame)
{
    m_imu->SetWorldPose(worldPose(m_imuEntity, ecm));
    m_imu->SetAngularVelocity(
        ecm.ComponentData<components::AngularVelocity>(m_imuEntity).value_or(Vector3d::Zero));
    m_imu->SetLinearAcceleration(
        ecm.ComponentData<components::LinearAcceleration>(m_imuEntity).value_or(Vector3d::Zero));
    // Forced: each step gives a sample, whatever the rate of the model.
    if (!update(*m_imu, time, true))
    {
        gzerr << "Sensor [" << m_imu->Name() << "]: no sample at this step" << '\n';
        return false;
    }
    frame.angularRate = vectorOf(m_imu->AngularVelocity());
    frame.acceleration = vectorOf(m_imu->LinearAcceleration());

    m_compass->SetWorldPose(worldPose(m_compassEntity, ecm));
    frame.hasField = update(*m_compass, time, false);
    if (frame.hasField)
    {
        frame.field = vectorOf(m_compass->MagneticField() * MICROTESLA_PER_TESLA);
    }

    const double altitude = worldPose(m_barometerEntity, ecm).Pos().Z();
    const std::optional<double> pressure =
        m_barometer ? m_barometer->measure(time, altitude) : std::nullopt;
    frame.hasPressure = pressure.has_value();
    if (pressure)
    {
        frame.pressure = static_cast<float>(*pressure);
    }
    return true;
}

} // namespace quadrille::sim
