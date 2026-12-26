#include "attitude/services/complementary_filter.hpp"

#include "attitude/constants/filter_settings.hpp"
#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/types/field_result.hpp"
#include "attitude/utilities/are_stopped.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace quadrille::attitude
{

namespace
{

    /** @brief How much the gravity corrects, in a second */
    struct Gains
    {
        float gravity{0}; ///< The share of the gap to it that the orientation takes
        float offset{0};  ///< What the learnt offset takes of the gap, in rad/s for a radian
    };

    /** @brief The gains of an acceleration, by its norm: none when it is not that of the gravity */
    Gains gainsOf(float strength, const motor::MotorThrusts &thrusts)
    {
        const float weight = 1.0F - (std::fabs(strength - GRAVITY) / (GRAVITY_TOLERANCE * GRAVITY));
        if (weight <= 0.0F)
        {
            return {};
        }
        if (areStopped(thrusts))
        {
            return {.gravity = GROUND_GRAVITY_GAIN, .offset = GROUND_OFFSET_GAIN};
        }
        return {.gravity = weight * GRAVITY_GAIN, .offset = weight * OFFSET_GAIN};
    }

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
    return m_orientation.start(acceleration, field);
}

void ComplementaryFilter::step(const FilterSample &sample)
{
    imu::Vector3 rate = addScaled(sample.angularRate, -1.0F, m_offset);
    const float strength = norm(sample.acceleration);
    const Gains gains = gainsOf(strength, sample.thrusts);
    if (gains.gravity > 0.0F)
    {
        const imu::Vector3 up = m_orientation.up();
        const imu::Vector3 measured = addScaled({}, 1.0F / strength, sample.acceleration);
        // The turn that takes up to the measured one, as an axis times the sine of its angle.
        const imu::Vector3 gap = cross(measured, up);
        if (dot(measured, up) > LEAST_LEARNING_COS)
        {
            const imu::Vector3 offset = addScaled(m_offset, -gains.offset * sample.span, gap);
            m_offset = {.x = held(offset.x), .y = held(offset.y), .z = held(offset.z)};
        }
        rate = addScaled(rate, gains.gravity, gap);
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
