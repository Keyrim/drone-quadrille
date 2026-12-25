#include "attitude/services/complementary_filter.hpp"

#include "attitude/constants/filter_settings.hpp"
#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/types/field_result.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace quadrille::attitude
{

namespace
{

    /** @brief A value held within MOST_OFFSET, on either side */
    float held(float offset)
    {
        return std::clamp(offset, -MOST_OFFSET, MOST_OFFSET);
    }

} // namespace

FieldResult ComplementaryFilter::start(const imu::Vector3 &acceleration,
                                       const std::optional<imu::Vector3> &field)
{
    m_offset = {};
    m_steps = 0;
    return m_orientation.start(acceleration, field);
}

void ComplementaryFilter::step(const FilterSample &sample)
{
    const bool isFirst = m_steps < FIRST_STEPS;
    if (isFirst)
    {
        ++m_steps;
    }

    imu::Vector3 rate = addScaled(sample.angularRate, -1.0F, m_offset);
    const float strength = norm(sample.acceleration);
    if (std::fabs(strength - GRAVITY) < GRAVITY_TOLERANCE * GRAVITY)
    {
        const imu::Vector3 up = m_orientation.up();
        const imu::Vector3 measured = addScaled({}, 1.0F / strength, sample.acceleration);
        // The turn that takes up to the measured one, as an axis times the sine of its angle.
        const imu::Vector3 gap = cross(measured, up);
        if (dot(measured, up) > LEAST_LEARNING_COS)
        {
            const float gain = isFirst ? FIRST_OFFSET_GAIN : OFFSET_GAIN;
            const imu::Vector3 offset = addScaled(m_offset, -gain * sample.span, gap);
            m_offset = {.x = held(offset.x), .y = held(offset.y), .z = held(offset.z)};
        }
        rate = addScaled(rate, isFirst ? FIRST_GRAVITY_GAIN : GRAVITY_GAIN, gap);
    }
    m_orientation.turn(addScaled({}, sample.span, rate), sample.span);
}

FieldResult ComplementaryFilter::takeField(const imu::Vector3 &field)
{
    return m_orientation.takeField(field);
}

Quaternion ComplementaryFilter::orientation() const
{
    return m_orientation.orientation();
}

imu::Vector3 ComplementaryFilter::learntOffset() const
{
    return m_offset;
}

bool ComplementaryFilter::hasNorth() const
{
    return m_orientation.hasNorth();
}

} // namespace quadrille::attitude
