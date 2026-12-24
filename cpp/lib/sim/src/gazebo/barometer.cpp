#include "gazebo/barometer.hpp"

#include "gazebo/pressure_at.hpp"

#include <gz/msgs/convert/StdTypes.hh>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/header.pb.h>
#include <gz/sensors/Noise.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/AirPressure.hh>
#include <sdf/Noise.hh>
#include <sdf/Sensor.hh>

#include <chrono>
#include <optional>

namespace quadrille::sim
{

Barometer::LoadResult Barometer::load(const sdf::Sensor &model)
{
    const sdf::AirPressure *barometer = model.AirPressureSensor();
    if (barometer == nullptr)
    {
        return LoadResult::NOT_A_BAROMETER;
    }
    m_topic = m_node.Advertise<gz::msgs::FluidPressure>(
        gz::transport::TopicUtils::AsValidTopic(model.Topic()));
    if (!m_topic)
    {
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

    gz::msgs::FluidPressure message;
    *message.mutable_header()->mutable_stamp() = gz::msgs::Convert(time);
    auto *frame = message.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value(m_frame);
    message.set_pressure(pressure);
    m_topic.Publish(message);
    return pressure;
}

} // namespace quadrille::sim
