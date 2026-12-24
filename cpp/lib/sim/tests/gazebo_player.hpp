#pragma once

#include "sim/models/sensor_topics.hpp"

#include <act_os/clock.hpp>

#include <gz/msgs/clock.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/header.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/time.pb.h>
#include <gz/transport/Node.hh>

#include <chrono>
#include <cstdint>
#include <string>

namespace quadrille::sim
{

/**
 * @brief The test in the place of Gazebo: publishes its clock and the three sensors of a drone, on
 *        topics of the tests
 */
class GazeboPlayer
{
  public:
    using Duration = act::os::Clock::duration; ///< A simulated time

    /** @brief What the accelerometer of a drone at rest measures along Z, in m/s^2 */
    static constexpr double GRAVITY = 9.8;

    /** @brief The topic of the clock */
    inline static const std::string CLOCK_TOPIC{"/quadrille/test/steps/clock"};

    /** @return The topics of the sensors */
    static SensorTopics Sensors()
    {
        return {.imu = "/quadrille/test/steps/imu",
                .compass = "/quadrille/test/steps/compass",
                .barometer = "/quadrille/test/steps/barometer"};
    }

    /** @brief The clock, at a time */
    void clock(Duration time)
    {
        gz::msgs::Clock message;
        SetTime(*message.mutable_sim(), time);
        m_clock.Publish(message);
    }

    /** @brief A sample of the IMU, level, at a time, with a rate around X in rad/s */
    void imu(Duration time, double rate = 0.0)
    {
        gz::msgs::IMU message;
        SetTime(*message.mutable_header()->mutable_stamp(), time);
        message.mutable_angular_velocity()->set_x(rate);
        message.mutable_linear_acceleration()->set_z(GRAVITY);
        m_imu.Publish(message);
    }

    /** @brief A field of the compass, in tesla, at a time */
    void compass(Duration time, double x, double y, double z)
    {
        gz::msgs::Magnetometer message;
        SetTime(*message.mutable_header()->mutable_stamp(), time);
        message.mutable_field_tesla()->set_x(x);
        message.mutable_field_tesla()->set_y(y);
        message.mutable_field_tesla()->set_z(z);
        m_compass.Publish(message);
    }

    /** @brief A pressure, in pascals, at a time */
    void barometer(Duration time, double pressure)
    {
        gz::msgs::FluidPressure message;
        SetTime(*message.mutable_header()->mutable_stamp(), time);
        message.set_pressure(pressure);
        m_barometer.Publish(message);
    }

  private:
    static void SetTime(gz::msgs::Time &message, Duration time)
    {
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time);
        message.set_sec(seconds.count());
        message.set_nsec(static_cast<std::int32_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(time - seconds).count()));
    }

    gz::transport::Node m_node;
    gz::transport::Node::Publisher m_clock{m_node.Advertise<gz::msgs::Clock>(CLOCK_TOPIC)};
    gz::transport::Node::Publisher m_imu{m_node.Advertise<gz::msgs::IMU>(Sensors().imu)};
    gz::transport::Node::Publisher m_compass{
        m_node.Advertise<gz::msgs::Magnetometer>(Sensors().compass)};
    gz::transport::Node::Publisher m_barometer{
        m_node.Advertise<gz::msgs::FluidPressure>(Sensors().barometer)};
};

} // namespace quadrille::sim
