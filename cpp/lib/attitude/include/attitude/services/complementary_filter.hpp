#pragma once

#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/tracked_orientation.hpp"
#include "attitude/types/field_result.hpp"
#include "imu/models/vector3.hpp"

#include <optional>

namespace quadrille::attitude
{

/**
 * @brief The simple filter: the orientation follows the gyroscope, and is pulled slowly towards
 *        what the gravity and the north say
 * @note The acceleration corrects the roll and the pitch, and the offset learnt, while its norm is
 *       about that of the gravity: fast while the motors are cut; in flight slowly, and the less
 *       the farther its norm is. Its settings are in filter_settings.hpp.
 */
class ComplementaryFilter final : public AbsAttitudeFilter
{
  public:
    FieldResult start(const imu::Vector3 &acceleration,
                      const std::optional<imu::Vector3> &field) override;

    void step(const FilterSample &sample) override;

    [[nodiscard]] FieldResult takeField(const imu::Vector3 &field) override;

    [[nodiscard]] Quaternion orientation() const override;

    [[nodiscard]] imu::Vector3 learntOffset() const override;

    [[nodiscard]] bool hasNorth() const override;

  private:
    TrackedOrientation m_orientation;
    imu::Vector3 m_offset; ///< The learnt offset, in rad/s
};

} // namespace quadrille::attitude
