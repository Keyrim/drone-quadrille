#pragma once

#include "flight/models/flight_data.hpp"
#include "flight/services/abs_flight_listener.hpp"

#include <functional>
#include <vector>

namespace quadrille::flight
{

/**
 * @brief A listener of flight for the tests: keeps every data, in order
 * @note Allocates: on the laptop only.
 */
class RecordingFlightListener final : public AbsFlightListener
{
  public:
    RecordingFlightListener() = default;
    ~RecordingFlightListener() = default;
    RecordingFlightListener(const RecordingFlightListener &) = delete;
    RecordingFlightListener(RecordingFlightListener &&) = delete;
    RecordingFlightListener &operator=(const RecordingFlightListener &) = delete;
    RecordingFlightListener &operator=(RecordingFlightListener &&) = delete;

    void onFlightData(const FlightData &data) override
    {
        told.push_back(data);
        if (whenTold)
        {
            whenTold(data);
        }
    }

    std::vector<FlightData> told;                     ///< The data told, in order
    std::function<void(const FlightData &)> whenTold; ///< Run at the end of each call, if set
};

} // namespace quadrille::flight
