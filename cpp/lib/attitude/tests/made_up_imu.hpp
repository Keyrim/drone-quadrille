#pragma once

#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_state.hpp"

#include <act_os/clock.hpp>

#include <chrono>
#include <cstdint>
#include <optional>

namespace quadrille::attitude
{

/** @brief The samples between two turns of the compass */
inline constexpr std::uint32_t COMPASS_EVERY = 14;

/** @brief What a drone at rest measures, its nose to the north, level */
inline constexpr imu::Vector3 LEVEL_UP{.x = 0.0F, .y = 0.0F, .z = 9.81F};
inline constexpr imu::Vector3 LEVEL_FIELD{.x = 21.0F, .y = 0.0F, .z = -43.0F};

/** @brief The data that imu tells of a drone, made up: each sample, and each change of state, a
 *         PERIOD after the one before */
class MadeUpImu
{
  public:
    /** @brief The time between two data */
    static constexpr act::os::Clock::duration PERIOD{std::chrono::milliseconds{1}};

    /** @brief A change of state, which the next samples keep */
    [[nodiscard]] imu::ImuData change(imu::ImuState state)
    {
        m_state = state;
        return emptySample();
    }

    /** @brief A sample */
    [[nodiscard]] imu::ImuData sample(const imu::Vector3 &rate, const imu::Vector3 &acceleration)
    {
        time += PERIOD;
        return {.state = m_state,
                .time = time,
                .measures = {.angularRate = rate, .acceleration = acceleration}};
    }

    /** @brief A sample whose read failed */
    [[nodiscard]] imu::ImuData emptySample()
    {
        time += PERIOD;
        return {.state = m_state, .time = time, .measures = {}};
    }

    /** @brief A turn of the compass, at the time of the last sample */
    [[nodiscard]] imu::CompassData compass(imu::CompassState state,
                                           const std::optional<imu::Vector3> &field) const
    {
        return {.state = state, .time = time, .magneticField = field};
    }

    /** @brief The time of the last data; far from zero, as the logical clock may be */
    act::os::Clock::time_point time{std::chrono::hours{3}};

  private:
    imu::ImuState m_state{imu::ImuState::STARTING};
};

} // namespace quadrille::attitude
