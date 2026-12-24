#include "flight_recorder.hpp"

#include "attitude/models/attitude_data.hpp"
#include "flight_record.hpp"
#include "rotor_watch.hpp"
#include "sim/utilities/time_of.hpp"

#include <gz/msgs/model.pb.h>
#include <gz/msgs/pose_v.pb.h>

#include <chrono>
#include <mutex>
#include <optional>
#include <string_view>

namespace quadrille
{

FlightRecorder::FlightRecorder(std::string_view drone)
    : m_drone(drone)
{
}

void FlightRecorder::onAttitude(const attitude::AttitudeData &data)
{
    if (!data.angularRate.has_value())
    {
        return;
    }
    const std::scoped_lock guard{m_mutex};
    m_lastRate = std::chrono::steady_clock::now();
    if (m_record.rates.empty())
    {
        m_firstRate = m_lastRate;
    }
    m_record.rates.push_back({.time = data.time, .value = *data.angularRate});
}

void FlightRecorder::onRotors(const gz::msgs::Model &model)
{
    const std::optional<RotorSpeeds> speeds = rotorSpeedsOf(model);
    if (speeds.has_value())
    {
        const std::scoped_lock guard{m_mutex};
        m_record.rotors.push_back({.time = sim::timeOf(model.header().stamp()), .value = *speeds});
    }
}

void FlightRecorder::onPoses(const gz::msgs::Pose_V &poses)
{
    for (const gz::msgs::Pose &pose : poses.pose())
    {
        if (pose.name() == m_drone)
        {
            const std::scoped_lock guard{m_mutex};
            m_record.positions.push_back({.time = sim::timeOf(poses.header().stamp()),
                                          .value = {.x = pose.position().x(),
                                                    .y = pose.position().y(),
                                                    .z = pose.position().z()}});
            return;
        }
    }
}

flight::FlightRecord FlightRecorder::record() const
{
    const std::scoped_lock guard{m_mutex};
    return m_record;
}

double FlightRecorder::realTimeFactor() const
{
    const std::scoped_lock guard{m_mutex};
    if (m_lastRate == m_firstRate)
    {
        return 0.0;
    }
    using Seconds = std::chrono::duration<double>;
    return Seconds{m_record.rates.back().time - m_record.rates.front().time} /
           Seconds{m_lastRate - m_firstRate};
}

} // namespace quadrille
