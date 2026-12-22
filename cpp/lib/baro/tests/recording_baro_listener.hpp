#pragma once

#include "baro/models/baro_data.hpp"
#include "baro/services/abs_baro_listener.hpp"

#include <functional>
#include <vector>

namespace quadrille::baro
{

/**
 * @brief A listener of baro for the tests: keeps every data, in order
 * @note Allocates: on the laptop only.
 */
class RecordingBaroListener final : public AbsBaroListener
{
  public:
    RecordingBaroListener() = default;
    ~RecordingBaroListener() = default;
    RecordingBaroListener(const RecordingBaroListener &) = delete;
    RecordingBaroListener(RecordingBaroListener &&) = delete;
    RecordingBaroListener &operator=(const RecordingBaroListener &) = delete;
    RecordingBaroListener &operator=(RecordingBaroListener &&) = delete;

    void onBaroData(const BaroData &data) override
    {
        this->data.push_back(data);
        if (whenTold)
        {
            whenTold();
        }
    }

    std::vector<BaroData> data;     ///< The data told, in order
    std::function<void()> whenTold; ///< Run at the end of each call, if set
};

} // namespace quadrille::baro
