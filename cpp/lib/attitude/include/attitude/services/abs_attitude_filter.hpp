#pragma once

#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/types/field_result.hpp"
#include "imu/models/vector3.hpp"

#include <optional>

namespace quadrille::attitude
{

/**
 * @brief What gives the orientation of the drone from the measures of imu, calibrated, in the axes
 *        of the drone
 * @note No clock, no log and no thread: it is called from one thread, start() first, with values
 *       that are all finite but those of a field.
 */
class AbsAttitudeFilter
{
  public:
    /**
     * @brief Start from the measures of a still drone, at any angle; what was known is forgotten
     * @param acceleration The acceleration, in m/s^2, not zero: up
     * @param field The magnetic field, in microtesla, if any: the north. With none, or one that
     *        takeField() would refuse, the heading is 0 until the first field taken
     * @return What became of the field
     */
    virtual FieldResult start(const imu::Vector3 &acceleration,
                              const std::optional<imu::Vector3> &field) = 0;

    /**
     * @brief Turn the orientation by a sample of the IMU, and correct what the sample says of it
     * @param sample The sample
     */
    virtual void step(const FilterSample &sample) = 0;

    /**
     * @brief Correct the heading by a field, and the heading only: a turn around the vertical,
     *        whatever the field is
     * @note The first one taken since a start without one gives the heading at once.
     * @param field The magnetic field, in microtesla
     * @return OK, or why it was refused, the orientation then unchanged
     */
    [[nodiscard]] virtual FieldResult takeField(const imu::Vector3 &field) = 0;

    /** @return The orientation, of norm 1 */
    [[nodiscard]] virtual Quaternion orientation() const = 0;

    /** @return The offset of the gyroscope learnt since the start, in rad/s: to be taken off an
     *          angular rate */
    [[nodiscard]] virtual imu::Vector3 learntOffset() const = 0;

    /** @return Whether a field gave the heading since the start */
    [[nodiscard]] virtual bool hasNorth() const = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsAttitudeFilter() = default;
};

} // namespace quadrille::attitude
