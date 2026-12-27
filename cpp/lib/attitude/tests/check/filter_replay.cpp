#include "filter_replay.hpp"

#include "attitude/constants/control_settings.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/models/quaternion.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/utilities/are_stopped.hpp"
#include "attitude_comparison.hpp"
#include "diag/services/diag_manager.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_state.hpp"
#include "motor/models/motor_thrusts.hpp"
#include "recorded_flight.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace quadrille::attitude
{

namespace
{

    /** @brief Above it the drone is up, in m: then the ground ends its flight */
    constexpr float UP_HEIGHT = 0.5F;

    /** @brief Under it the drone is on the ground, in m */
    constexpr float GROUND_HEIGHT = 0.10F;

    /** @brief Keeps the last attitude it is told */
    class LastAttitude final : public AbsAttitudeListener
    {
      public:
        void onAttitude(const AttitudeData &data) override
        {
            orientation = data.orientation;
        }

        std::optional<Quaternion> orientation; ///< The orientation; none unless READY
    };

    /** @brief The gaps of the flight that is being replayed */
    struct Flight
    {
        FlightFigures figures;     ///< Its times and its rows without a number
        std::vector<float> tilts;  ///< In degrees
        std::vector<float> turned; ///< Those of the heading, in degrees, without their sign
        bool wasUp{false};         ///< Whether the drone was above UP_HEIGHT
        bool isDown{false};        ///< Whether the ground ended it, the motors still turning
    };

    GapFigures figuresOf(std::vector<float> &gaps)
    {
        if (gaps.empty())
        {
            return {};
        }
        const float last = gaps.back();
        std::ranges::sort(gaps);
        const std::size_t half = gaps.size() / 2;
        const float median =
            gaps.size() % 2 == 1 ? gaps[half] : (gaps[half - 1] + gaps[half]) / 2.0F;
        return {.median = median, .largest = gaps.back(), .last = last};
    }

    /** @brief Add a row to a flight, or end it at the ground */
    void add(Flight &flight, const RecordedRow &row, const std::optional<Quaternion> &estimated)
    {
        const float height = row.height.value_or(UP_HEIGHT);
        flight.wasUp = flight.wasUp || height > UP_HEIGHT;
        flight.isDown = flight.isDown || (flight.wasUp && height < GROUND_HEIGHT);
        if (flight.isDown)
        {
            return;
        }
        flight.figures.end = row.time;
        if (!estimated.has_value() || !row.exact.has_value())
        {
            return;
        }
        const AttitudeGap gap = gapOf(*estimated, *row.exact);
        if (!std::isfinite(gap.tilt) || !std::isfinite(gap.heading))
        {
            ++flight.figures.notNumbers;
            return;
        }
        flight.tilts.push_back(gap.tilt);
        flight.turned.push_back(std::fabs(gap.heading));
    }

} // namespace

std::vector<FlightFigures> replay(AbsAttitudeFilter &filter,
                                  std::span<const RecordedRow> rows,
                                  diag::DiagManager &diag)
{
    LastAttitude attitude;
    AttitudeEstimator estimator(diag, filter, attitude);
    std::vector<FlightFigures> flights;
    std::optional<Flight> flight;
    const auto endFlight = [&flights, &flight] {
        if (flight.has_value())
        {
            flight->figures.tilt = figuresOf(flight->tilts);
            flight->figures.heading = figuresOf(flight->turned);
            flights.push_back(flight->figures);
            flight.reset();
        }
    };

    motor::MotorThrusts before;
    bool hasTakenOff = false; // As RateController::hasTakenOff(), which is not recorded
    for (const RecordedRow &row : rows)
    {
        if (row.angularRate.has_value() && row.acceleration.has_value())
        {
            estimator.onImuData(
                {.state = imu::ImuState::MEASURING,
                 .time = row.time,
                 .measures = {.angularRate = row.angularRate, .acceleration = row.acceleration}},
                before,
                hasTakenOff);
        }
        if (row.field.has_value())
        {
            estimator.onCompassData({.state = imu::CompassState::MEASURING,
                                     .time = row.time,
                                     .magneticField = row.field});
        }
        before = row.thrusts.value_or(motor::MotorThrusts{});
        hasTakenOff =
            !areStopped(before) && (hasTakenOff || row.throttle.value_or(0.0F) > TAKE_OFF_THROTTLE);
        if (areStopped(before))
        {
            endFlight();
            continue;
        }
        if (!flight.has_value())
        {
            flight.emplace();
            flight->figures.start = row.time;
        }
        add(*flight, row, attitude.orientation);
    }
    endFlight();
    return flights;
}

} // namespace quadrille::attitude
