#pragma once

#include "rc/models/rc_data.hpp"
#include "rc/services/abs_rc_listener.hpp"

#include <vector>

namespace quadrille::rc
{

/**
 * @brief A listener of rc for the tests: keeps every data, in order
 * @note Allocates: on the laptop only.
 */
class RecordingRcListener final : public AbsRcListener
{
  public:
    RecordingRcListener() = default;
    ~RecordingRcListener() = default;
    RecordingRcListener(const RecordingRcListener &) = delete;
    RecordingRcListener(RecordingRcListener &&) = delete;
    RecordingRcListener &operator=(const RecordingRcListener &) = delete;
    RecordingRcListener &operator=(RecordingRcListener &&) = delete;

    void onRcData(const RcData &data) override
    {
        this->data.push_back(data);
    }

    std::vector<RcData> data; ///< The data told, in order
};

} // namespace quadrille::rc
