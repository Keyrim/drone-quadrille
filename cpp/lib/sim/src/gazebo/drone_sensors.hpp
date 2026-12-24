#pragma once

#include "gazebo/barometer.hpp"
#include "sim/models/step_frame.hpp"

#include <gz/sensors/ImuSensor.hh>
#include <gz/sensors/MagnetometerSensor.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

namespace quadrille::sim
{

/** @brief The IMU, the compass and the barometer of a drone in Gazebo, made from its model, their
 *         noise included. Each publishes what it measures, on the topic that Gazebo gives it */
class DroneSensors final
{
  public:
    /** @brief What became of a make() */
    enum class MakeResult : std::uint8_t
    {
        OK,      ///< The three sensors measure
        MISSING, ///< The model has not the three sensors
        REFUSED  ///< Gazebo refused a sensor of the model
    };

    /** @brief What became of a read() */
    enum class ReadResult : std::uint8_t
    {
        OK,       ///< The IMU gave its sample
        NO_SAMPLE ///< The IMU failed: the frame is not to be used
    };

    /**
     * @brief Make the three sensors, in place of those made before; the reason of a failure is
     *        logged
     * @param model The entity of the drone
     * @param ecm The entities of the world
     * @return OK when the three sensors measure
     */
    [[nodiscard]] MakeResult make(gz::sim::Entity model,
                                  const gz::sim::EntityComponentManager &ecm);

    /**
     * @brief Measure, after the physics of a step; to be called only once make() returned OK
     *
     * The IMU measures at each call, the compass and the barometer at the rate of their model. When
     * the IMU fails, which is logged, the two others wait for the next step; a compass that fails
     * gives no new field.
     * @param time The simulated time, later than at the call before
     * @param ecm The entities of the world
     * @param frame Set to what the sensors measured when the result is OK
     * @return OK when the IMU gave its sample
     */
    [[nodiscard]] ReadResult read(std::chrono::steady_clock::duration time,
                                  const gz::sim::EntityComponentManager &ecm,
                                  StepFrame &frame);

  private:
    gz::sim::Entity m_imuEntity{gz::sim::kNullEntity};       ///< Of the IMU, in the world
    gz::sim::Entity m_compassEntity{gz::sim::kNullEntity};   ///< Of the compass, in the world
    gz::sim::Entity m_barometerEntity{gz::sim::kNullEntity}; ///< Of the barometer, in the world
    std::unique_ptr<gz::sensors::ImuSensor> m_imu;
    std::unique_ptr<gz::sensors::MagnetometerSensor> m_compass;
    std::optional<Barometer> m_barometer;
};

} // namespace quadrille::sim
