#pragma once

#include "imu/models/imu_data.hpp"
#include "imu/services/abs_imu_listener.hpp"

#include <vector>

namespace quadrille::imu
{

/**
 * @brief A listener of imu for the tests: keeps every data, in order
 * @note Allocates: on the laptop only.
 */
class RecordingImuListener final : public AbsImuListener
{
  public:
    RecordingImuListener() = default;
    ~RecordingImuListener() = default;
    RecordingImuListener(const RecordingImuListener &) = delete;
    RecordingImuListener(RecordingImuListener &&) = delete;
    RecordingImuListener &operator=(const RecordingImuListener &) = delete;
    RecordingImuListener &operator=(RecordingImuListener &&) = delete;

    void onImuData(const ImuData &data) override
    {
        this->data.push_back(data);
    }

    std::vector<ImuData> data; ///< The data told, in order
};

} // namespace quadrille::imu
