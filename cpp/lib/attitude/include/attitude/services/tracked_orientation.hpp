#pragma once

#include "attitude/models/quaternion.hpp"
#include "attitude/types/field_result.hpp"
#include "imu/models/vector3.hpp"

#include <optional>

namespace quadrille::attitude
{

/**
 * @brief An orientation that starts from the measures of a still drone, turns as it is told, and
 *        takes the north from the compass
 * @note No clock, no log and no thread. The settings of the compass are in filter_settings.hpp.
 */
class TrackedOrientation
{
  public:
    /**
     * @brief Start from the measures of a still drone, at any angle; what was known is forgotten
     * @param acceleration The acceleration, in m/s^2, not zero: up
     * @param field The magnetic field, in microtesla, if any: the north. With none, or one that
     *        takeField() would refuse, the heading is 0 until the first field taken
     * @return What became of the field
     */
    FieldResult start(const imu::Vector3 &acceleration, const std::optional<imu::Vector3> &field);

    /**
     * @brief Turn the orientation
     * @param rotation The axis, in the axes of the drone, times the angle in radians
     * @param span The time that the drone took to turn so, in seconds; 0 for a correction
     */
    void turn(const imu::Vector3 &rotation, float span);

    /**
     * @brief Turn towards the north that a field gives, around the vertical only
     * @note The first one taken since a start without one gives the heading at once; then, each
     *       closes a share of the gap that grows with the time since the field before.
     * @param field The magnetic field, in microtesla
     * @return OK, or why it was refused, the orientation then unchanged
     */
    [[nodiscard]] FieldResult takeField(const imu::Vector3 &field);

    /** @return Up, of norm 1, in the axes of the drone */
    [[nodiscard]] imu::Vector3 up() const;

    /** @return The orientation, of norm 1 */
    [[nodiscard]] Quaternion orientation() const;

    /** @return Whether a field gave the heading since the start */
    [[nodiscard]] bool hasNorth() const;

  private:
    Quaternion m_orientation;
    float m_spanSinceField{0.0F}; ///< Since the last field given, taken or not, in seconds
    bool m_hasNorth{false};
};

} // namespace quadrille::attitude
