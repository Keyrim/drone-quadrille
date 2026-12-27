#pragma once

#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/types/field_result.hpp"
#include "imu/models/vector3.hpp"

#include <limits>
#include <optional>

namespace quadrille::attitude
{

/** @brief A filter for the tests that went wrong: everything it gives is not a number */
class BrokenAttitudeFilter final : public AbsAttitudeFilter
{
  public:
    FieldResult start(const imu::Vector3 & /*acceleration*/,
                      const std::optional<imu::Vector3> & /*field*/) override
    {
        return FieldResult::OK;
    }

    void step(const FilterSample & /*sample*/) override
    {
    }

    [[nodiscard]] FieldResult takeField(const imu::Vector3 & /*field*/) override
    {
        return FieldResult::OK;
    }

    [[nodiscard]] Quaternion orientation() const override
    {
        return {.w = NOT_A_NUMBER, .x = NOT_A_NUMBER, .y = NOT_A_NUMBER, .z = NOT_A_NUMBER};
    }

    [[nodiscard]] imu::Vector3 learntOffset() const override
    {
        return {.x = NOT_A_NUMBER, .y = NOT_A_NUMBER, .z = NOT_A_NUMBER};
    }

    [[nodiscard]] bool hasNorth() const override
    {
        return true;
    }

  private:
    static constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();
};

} // namespace quadrille::attitude
