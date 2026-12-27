#pragma once

#include "attitude/models/filter_sample.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/types/field_result.hpp"
#include "imu/models/vector3.hpp"

#include <optional>
#include <vector>

namespace quadrille::attitude
{

/**
 * @brief A filter for the tests: keeps what it is given, in order, and answers what a
 *        ComplementaryFilter given the same answers
 * @note Allocates: on the laptop only.
 */
class RecordingAttitudeFilter final : public AbsAttitudeFilter
{
  public:
    FieldResult start(const imu::Vector3 &acceleration,
                      const std::optional<imu::Vector3> &field) override
    {
        ++starts;
        return m_filter.start(acceleration, field);
    }

    void step(const FilterSample &sample) override
    {
        samples.push_back(sample);
        m_filter.step(sample);
    }

    [[nodiscard]] FieldResult takeField(const imu::Vector3 &field) override
    {
        fields.push_back(field);
        return m_filter.takeField(field);
    }

    [[nodiscard]] Quaternion orientation() const override
    {
        return m_filter.orientation();
    }

    [[nodiscard]] imu::Vector3 learntOffset() const override
    {
        return m_filter.learntOffset();
    }

    [[nodiscard]] bool hasNorth() const override
    {
        return m_filter.hasNorth();
    }

    std::vector<FilterSample> samples; ///< Those of step(), in order
    std::vector<imu::Vector3> fields;  ///< Those of takeField(), in order
    int starts{0};                     ///< The calls of start()

  private:
    ComplementaryFilter m_filter;
};

} // namespace quadrille::attitude
