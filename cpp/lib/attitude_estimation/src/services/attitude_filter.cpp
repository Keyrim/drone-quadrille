#include "attitude_estimation/services/attitude_filter.hpp"

#include "attitude_estimation/constants/filter_settings.hpp"
#include "attitude_estimation/models/quaternion.hpp"
#include "attitude_estimation/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace quadrille::attitude_estimation
{

namespace
{

    using FieldResult = AttitudeFilter::FieldResult;

    /** @brief The nose of the drone, in its axes */
    constexpr imu::Vector3 NOSE{.x = 1.0F, .y = 0.0F, .z = 0.0F};

    /** @brief What is under the drone, in its axes: where the nose came from when it is up */
    constexpr imu::Vector3 BELLY{.x = 0.0F, .y = 0.0F, .z = -1.0F};

    /** @brief What is over the drone, in its axes: where the nose came from when it is down */
    constexpr imu::Vector3 BACK{.x = 0.0F, .y = 0.0F, .z = 1.0F};

    /** @brief Up, in the axes of the room */
    constexpr imu::Vector3 VERTICAL{.x = 0.0F, .y = 0.0F, .z = 1.0F};

    /** @brief The least horizontal part of the nose that says where it points: 6 degrees from the
     *         vertical */
    constexpr float LEAST_HORIZONTAL_NOSE = 0.1F;

    /** @brief The part of a vector square to another one, of norm 1 */
    imu::Vector3 squareTo(const imu::Vector3 &direction, const imu::Vector3 &vector)
    {
        return addScaled(vector, -dot(vector, direction), direction);
    }

    /** @brief A vector, not zero, brought to a norm of 1 */
    imu::Vector3 unit(const imu::Vector3 &vector)
    {
        return addScaled({}, 1.0F / norm(vector), vector);
    }

    /** @brief Whether a field gives the north, up being given in its axes */
    FieldResult judge(const imu::Vector3 &field, const imu::Vector3 &up)
    {
        const float strength = norm(field);
        // A field that is not a number compares false with both limits.
        if (!std::isfinite(strength) || strength < LEAST_FIELD || strength > MOST_FIELD)
        {
            return FieldResult::NORM_OUT_OF_RANGE;
        }
        return norm(squareTo(up, field)) < LEAST_HORIZONTAL_FIELD ? FieldResult::TOO_VERTICAL
                                                                  : FieldResult::OK;
    }

    /** @brief A value held within MOST_OFFSET, on either side */
    float held(float offset)
    {
        return std::clamp(offset, -MOST_OFFSET, MOST_OFFSET);
    }

} // namespace

AttitudeFilter::FieldResult AttitudeFilter::start(const imu::Vector3 &acceleration,
                                                  const std::optional<imu::Vector3> &field)
{
    const imu::Vector3 up = unit(acceleration);
    const FieldResult result = field.has_value() ? judge(*field, up) : FieldResult::NONE;
    m_hasNorth = result == FieldResult::OK;
    imu::Vector3 north;
    if (field.has_value() && m_hasNorth)
    {
        north = squareTo(up, *field);
    }
    else
    {
        // The heading is 0: the nose is taken to the north.
        north = squareTo(up, NOSE);
        if (norm(north) < LEAST_HORIZONTAL_NOSE)
        {
            north = squareTo(up, up.x > 0.0F ? BELLY : BACK);
        }
    }
    m_orientation = fromUpAndNorth(up, unit(north));
    m_offset = {};
    m_steps = 0;
    m_spanSinceField = 0.0F;
    return result;
}

void AttitudeFilter::step(const imu::Vector3 &angularRate,
                          const imu::Vector3 &acceleration,
                          float span)
{
    const bool isFirst = m_steps < FIRST_STEPS;
    if (isFirst)
    {
        ++m_steps;
    }
    m_spanSinceField += span;

    imu::Vector3 rate = addScaled(angularRate, -1.0F, m_offset);
    const float strength = norm(acceleration);
    if (std::fabs(strength - GRAVITY) < GRAVITY_TOLERANCE * GRAVITY)
    {
        const imu::Vector3 up = rotate(inverse(m_orientation), VERTICAL);
        const imu::Vector3 measured = addScaled({}, 1.0F / strength, acceleration);
        // The turn that takes up to the measured one, as an axis times the sine of its angle.
        const imu::Vector3 gap = cross(measured, up);
        if (dot(measured, up) > LEAST_LEARNING_COS)
        {
            const float gain = isFirst ? FIRST_OFFSET_GAIN : OFFSET_GAIN;
            const imu::Vector3 offset = addScaled(m_offset, -gain * span, gap);
            m_offset = {.x = held(offset.x), .y = held(offset.y), .z = held(offset.z)};
        }
        rate = addScaled(rate, isFirst ? FIRST_GRAVITY_GAIN : GRAVITY_GAIN, gap);
    }
    m_orientation = normalized(product(m_orientation, fromRotation(addScaled({}, span, rate))));
}

AttitudeFilter::FieldResult AttitudeFilter::takeField(const imu::Vector3 &field)
{
    const float span = std::min(m_spanSinceField, MOST_FIELD_SPAN);
    m_spanSinceField = 0.0F;
    const FieldResult result = judge(field, rotate(inverse(m_orientation), VERTICAL));
    if (result != FieldResult::OK)
    {
        return result;
    }
    // In the room, the north is Y: the turn around the vertical that takes the field to it.
    const imu::Vector3 seen = rotate(m_orientation, field);
    const float gap = std::atan2(seen.x, seen.y);
    const float share = m_hasNorth ? NORTH_GAIN * span : 1.0F;
    m_hasNorth = true;
    m_orientation =
        normalized(product(fromRotation(addScaled({}, share * gap, VERTICAL)), m_orientation));
    return FieldResult::OK;
}

Quaternion AttitudeFilter::orientation() const
{
    return m_orientation;
}

imu::Vector3 AttitudeFilter::learntOffset() const
{
    return m_offset;
}

bool AttitudeFilter::hasNorth() const
{
    return m_hasNorth;
}

} // namespace quadrille::attitude_estimation
