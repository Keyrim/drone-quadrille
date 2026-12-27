#include "attitude/services/tracked_orientation.hpp"

#include "attitude/constants/filter_settings.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/types/field_result.hpp"
#include "attitude/utilities/rotations.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace quadrille::attitude
{

namespace
{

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

} // namespace

FieldResult TrackedOrientation::start(const imu::Vector3 &acceleration,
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
    m_spanSinceField = 0.0F;
    return result;
}

void TrackedOrientation::turn(const imu::Vector3 &rotation, float span)
{
    m_spanSinceField += span;
    m_orientation = normalized(product(m_orientation, fromRotation(rotation)));
}

FieldResult TrackedOrientation::takeField(const imu::Vector3 &field)
{
    const float span = std::min(m_spanSinceField, MOST_FIELD_SPAN);
    m_spanSinceField = 0.0F;
    const FieldResult result = judge(field, up());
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

imu::Vector3 TrackedOrientation::up() const
{
    return rotate(inverse(m_orientation), VERTICAL);
}

Quaternion TrackedOrientation::orientation() const
{
    return m_orientation;
}

bool TrackedOrientation::hasNorth() const
{
    return m_hasNorth;
}

} // namespace quadrille::attitude
