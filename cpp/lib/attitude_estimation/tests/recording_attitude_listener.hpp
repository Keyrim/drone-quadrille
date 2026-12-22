#pragma once

#include "attitude_estimation/models/attitude_data.hpp"
#include "attitude_estimation/services/abs_attitude_listener.hpp"

#include <vector>

namespace quadrille::attitude_estimation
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
    }

    std::vector<AttitudeData> data; ///< The data told, in order
};

} // namespace quadrille::attitude_estimation
