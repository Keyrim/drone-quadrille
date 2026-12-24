#pragma once

#include <gz/sensors/Noise.hh>
#include <gz/sensors/SensorTypes.hh>
#include <gz/transport/Node.hh>
#include <sdf/Sensor.hh>

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace quadrille::sim
{

/**
 * @brief The barometer of a drone in Gazebo: the pressure of the standard atmosphere, with the
 *        noise, the rate and the topic of its model
 *
 * AirPressureSensor, the barometer of Gazebo, publishes its pressure and gives no way to read it.
 */
class Barometer final
{
  public:
    /** @brief What became of a load() */
    enum class LoadResult : std::uint8_t
    {
        OK,              ///< The barometer measures
        NOT_A_BAROMETER, ///< The model is that of another sensor
        REFUSED          ///< Gazebo refused the topic
    };

    /**
     * @brief Take the model of the barometer, and announce its topic; to be called once
     * @param model The sensor of the SDF, its name and its topic set
     * @return OK when the barometer measures
     */
    [[nodiscard]] LoadResult load(const sdf::Sensor &model);

    /**
     * @brief Measure the pressure when it is time, at the rate of the model, and publish it
     * @param time The simulated time
     * @param altitude The altitude of the barometer in the world, in m
     * @return The pressure published, in pascal; empty when it is not time yet
     */
    [[nodiscard]] std::optional<double> measure(std::chrono::steady_clock::duration time,
                                                double altitude);

  private:
    gz::transport::Node m_node;
    gz::transport::Node::Publisher m_topic;
    gz::sensors::NoisePtr m_noise;   ///< Null when the model has none
    std::string m_frame;             ///< The frame of the messages
    double m_referenceAltitude{0.0}; ///< Of the origin of the world above the sea, in m
    std::chrono::steady_clock::duration m_period{0}; ///< 0 to measure at each step
    std::chrono::steady_clock::duration m_next{0};   ///< The time of the next measure
};

} // namespace quadrille::sim
