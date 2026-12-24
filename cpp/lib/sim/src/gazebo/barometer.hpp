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
     * @brief Take the model of the barometer, and announce its topic; the reason of a failure is
     *        logged
     * @param model The sensor of the SDF, its name and its topic set
     * @return OK when the barometer measures
     */
    [[nodiscard]] LoadResult load(const sdf::Sensor &model);

    /**
     * @brief Measure the pressure when it is time, at the rate of the model, and publish it; a
     *        message that does not leave is lost on the topic only
     * @param time The simulated time
     * @param altitude The altitude of the barometer in the world, in m
     * @return The pressure measured, in pascal; empty when it is not time yet
     */
    [[nodiscard]] std::optional<double> measure(std::chrono::steady_clock::duration time,
                                                double altitude);

  private:
    /** @brief Publish a pressure, in pascal, at a simulated time; a failure is logged */
    void publish(std::chrono::steady_clock::duration time, double pressure);

    std::optional<gz::transport::Node> m_node;             ///< None before load()
    std::optional<gz::transport::Node::Publisher> m_topic; ///< None before load()
    gz::sensors::NoisePtr m_noise;                         ///< Null when the model has none
    std::string m_name;                                    ///< Of the sensor, for the log
    std::string m_frame;                                   ///< The frame of the messages
    double m_referenceAltitude{0.0}; ///< Of the origin of the world above the sea, in m
    std::chrono::steady_clock::duration m_period{0}; ///< 0 to measure at each step
    std::chrono::steady_clock::duration m_next{0};   ///< The time of the next measure
};

} // namespace quadrille::sim
