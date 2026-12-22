#pragma once

#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/services/abs_imu_listener.hpp"

#include <cstddef>
#include <functional>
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
        if (whenTold)
        {
            whenTold();
        }
    }

    void onCompassData(const CompassData &data) override
    {
        compass.push_back(data);
        dataBeforeCompass.push_back(this->data.size());
        if (whenTold)
        {
            whenTold();
        }
    }

    std::vector<ImuData> data;        ///< The data told, in order
    std::vector<CompassData> compass; ///< The data of the compass told, in order
    std::vector<std::size_t>
        dataBeforeCompass; ///< For each data of the compass, how many data were told before it
    std::function<void()> whenTold; ///< Run at the end of each call, if set
};

} // namespace quadrille::imu
