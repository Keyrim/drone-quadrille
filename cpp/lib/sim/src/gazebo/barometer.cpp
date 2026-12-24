#include "gazebo/barometer.hpp"

#include "gazebo/pressure_at.hpp"

#include <gz/common/Console.hh>
#include <gz/msgs/convert/StdTypes.hh>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/header.pb.h>
#include <gz/sensors/Noise.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/AirPressure.hh>
#include <sdf/Noise.hh>
#include <sdf/Sensor.hh>

#include <chrono>
#include <exception>
#include <optional>

namespace quadrille::sim
{

Barometer::LoadResult Barometer::load(const sdf::Sensor &model)
{
    m_name = model.Name();
    const sdf::AirPressure *barometer = model.AirPressureSensor();
    if (barometer == nullptr)
    {
        gzerr << "Sensor [" << m_name << "] is not a barometer" << '\n';
        return LoadResult::NOT_A_BAROMETER;
    }
    // gz-transport may throw, from the making of the node on (CPP-5): turned into a refusal.
    try
    {
        m_node.emplace();
        m_topic = m_node->Advertise<gz::msgs::FluidPressure>(
            gz::transport::TopicUtils::AsValidTopic(model.Topic()));
        if (!*m_topic)
        {
            gzerr << "Sensor [" << m_name << "]: the topic [" << model.Topic() << "] is refused"
                  << '\n';
            return LoadResult::REFUSED;
        }
    }
    catch (const std::exception &error)
    {
        gzerr << "Sensor [" << m_name << "]: " << error.what() << '\n';
        return LoadResult::REFUSED;
    }
    const sdf::Noise &noise = barometer->PressureNoise();
    if (noise.Type() != sdf::NoiseType::NONE)
    {
        m_noise = gz::sensors::NoiseFactory::NewNoiseModel(noise);
    }
    m_frame = model.FrameId().empty() ? model.Name() : model.FrameId();
    m_referenceAltitude = barometer->ReferenceAltitude();
    if (model.UpdateRate() > 0.0)
    {
        m_period = std::chrono::round<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>{1.0 / model.UpdateRate()});
    }
    return LoadResult::OK;
}

std::optional<double> Barometer::measure(std::chrono::steady_clock::duration time, double altitude)
{
    if (time < m_next)
    {
        return std::nullopt;
    }
    if (m_period > std::chrono::steady_clock::duration::zero())
    {
        m_next = (time / m_period + 1) * m_period;
    }
    double pressure = pressureAt(m_referenceAltitude + altitude);
    if (m_noise)
    {
        pressure = m_noise->Apply(pressure);
    }
    publish(time, pressure);
    return pressure;
}

void Barometer::publish(std::chrono::steady_clock::duration time, double pressure)
{
    if (!m_topic)
    {
        return;
    }
    gz::msgs::FluidPressure message;
    *message.mutable_header()->mutable_stamp() = gz::msgs::Convert(time);
    auto *frame = message.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value(m_frame);
    message.set_pressure(pressure);
    // gz-transport may throw (CPP-5): the message is lost.
    try
    {
        m_topic->Publish(message);
    }
    catch (const std::exception &error)
    {
        gzerr << "Sensor [" << m_name << "]: a message is lost, " << error.what() << '\n';
    }
}

} // namespace quadrille::sim
