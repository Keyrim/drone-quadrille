#pragma once

#include "attitude/models/angles.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/utilities/angles_of.hpp"

#include <gtest/gtest.h>

#include <functional>
#include <vector>

namespace quadrille::attitude
{

/**
 * @brief A listener of the attitude for the tests: keeps every data, in order
 * @note Allocates: on the laptop only.
 */
class RecordingAttitudeListener final : public AbsAttitudeListener
{
  public:
    void onAttitude(const AttitudeData &data) override
    {
        this->data.push_back(data);
        if (duringCall)
        {
            duringCall();
        }
    }

    /** @return The last data told; there must be one */
    [[nodiscard]] const AttitudeData &last() const
    {
        return data.back();
    }

    /** @return The angles of the last data told; none when it has no orientation */
    [[nodiscard]] Angles lastAngles() const
    {
        EXPECT_TRUE(last().orientation.has_value());
        return anglesOf(last().orientation.value_or(Quaternion{}));
    }

    std::vector<AttitudeData> data;   ///< The data told, in order
    std::function<void()> duringCall; ///< What a test does in each call, once the data is kept
};

} // namespace quadrille::attitude
