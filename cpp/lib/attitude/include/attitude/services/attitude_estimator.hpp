#pragma once

#include "attitude/models/quaternion.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/types/field_result.hpp"
#include "attitude/types/heading_state.hpp"
#include "diag/services/logger.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/imu_state.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <act_foundation/services/abs_service.hpp>
#include <act_os/clock.hpp>

#include <cstdint>
#include <optional>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::attitude
{

class AbsAttitudeFilter;
class AbsAttitudeListener;

/**
 * @brief The attitude of the drone, made from each sample of the IMU that its manager gives it, and
 *        told to one listener in the same call
 * @note No thread and no timer: everything runs in the calls of its manager, one at a time. What
 *       expires is counted in samples.
 */
class AttitudeEstimator : public act::foundation::AbsService
{
  public:
    /** @brief The samples with values that a start is made from, 0.1 s; the drone is expected still
     *         meanwhile, and nothing checks it */
    static constexpr std::uint32_t START_SAMPLES = 100;

    /** @brief The least mean acceleration that says where up is at a start, in m/s^2: less, the
     *         drone falls, and the samples are gathered again */
    static constexpr float LEAST_START_ACCELERATION = 1.0F;

    /** @brief The samples in a row, with values or not, without an accepted field, after which the
     *         heading is DRIFTING, 1 s */
    static constexpr std::uint32_t DRIFTING_SAMPLES = 1000;

  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the service
     * @param filter What makes the orientation, given nothing by anyone else; must outlive the
     *        service
     * @param listener Told the attitude; must outlive the service
     * @param observed A second filter, given each call that the first one is, just after it, and
     *        whose answers change nothing of the attitude told; nullptr for none, else it must
     *        outlive the service
     */
    AttitudeEstimator(diag::DiagManager &diag,
                      AbsAttitudeFilter &filter,
                      AbsAttitudeListener &listener,
                      AbsAttitudeFilter *observed = nullptr);

    /** @brief Nothing special */
    ~AttitudeEstimator() override = default;

  public:
    /**
     * @brief Nothing to start: the calls of its manager do everything
     * @return true
     */
    bool init() override;

    /**
     * @brief Take a sample of the IMU, or a change of its state, and tell the attitude it makes
     * @note A sample that is not finite is taken as one without values: a single one would stay in
     *       the orientation for good.
     * @param data The data of imu
     * @param thrusts Those given to motor before the sample, which the motors followed until it;
     *        four 0 when they are cut
     * @param hasTakenOff Whether the drone had then taken off, as RateController has it
     */
    void onImuData(const imu::ImuData &data, const motor::MotorThrusts &thrusts, bool hasTakenOff);

    /**
     * @brief Take a turn of the compass: a field accepted corrects the heading, told at the next
     *        sample
     * @param data The data of the compass
     */
    void onCompassData(const imu::CompassData &data);

    /**
     * @brief Get what the filter learnt of the offset of the gyroscope since the last start
     * @note From a call of the listener, or from the thread that calls onImuData().
     * @return The offset, in rad/s, in the axes of the drone
     */
    [[nodiscard]] imu::Vector3 learntOffset() const;

    /**
     * @brief Get the orientation that the observed filter makes, at the last sample
     * @note As learntOffset().
     * @return None without an observed filter, unless READY, or when one of its numbers is not
     *         finite
     */
    [[nodiscard]] std::optional<Quaternion> observedOrientation() const;

  private:
    /**
     * @brief Follow a new state of the IMU: lost, or a start from nothing
     * @param state The state
     * @param time When it changed
     */
    void takeImuState(imu::ImuState state, act::os::Clock::time_point time);

    /**
     * @brief Whether the values of a sample are numbers that can be calculated with; logs the first
     *        sample whose values are not
     * @param angularRate Its angular rate
     * @param acceleration Its acceleration
     * @return true when both are finite
     */
    [[nodiscard]] bool areFinite(const imu::Vector3 &angularRate, const imu::Vector3 &acceleration);

    /** @brief Forget the samples and the field gathered for a start */
    void gatherAgain();

    /**
     * @brief Gather a sample for the start, and start at the last one
     * @param angularRate Its angular rate
     * @param acceleration Its acceleration
     * @param time Its time
     */
    void gather(const imu::Vector3 &angularRate,
                const imu::Vector3 &acceleration,
                act::os::Clock::time_point time);

    /** @brief Keep the orientation of the observed filter, if there is one; logs the first one
     *         since a start that is not finite */
    void lookAtObserved();

    /** @brief Count a sample without an accepted field; at the last one, the heading is DRIFTING */
    void countWithoutField();

    /**
     * @brief Set the state, log it, and tell it; nothing when it is the one last told
     * @param state The state, not READY
     * @param time When it changed
     */
    void tellState(AttitudeState state, act::os::Clock::time_point time);

    /**
     * @brief Tell the orientation, at a sample
     * @param angularRate Its angular rate
     * @param time Its time
     */
    void tellOrientation(const imu::Vector3 &angularRate, act::os::Clock::time_point time);

  private:
    diag::Logger m_logger;
    AbsAttitudeFilter &m_filter;
    AbsAttitudeListener &m_listener;
    AbsAttitudeFilter *m_observed;                   ///< nullptr for none
    std::optional<Quaternion> m_observedOrientation; ///< At the last sample
    /** @brief The state last told, none before the first call of imu */
    std::optional<AttitudeState> m_state;
    HeadingState m_heading{HeadingState::DRIFTING};
    /** @brief The last state of the IMU, none before its first call */
    std::optional<imu::ImuState> m_imuState;
    /** @brief The time of the last sample with values: the next one turns from there */
    act::os::Clock::time_point m_lastTime;
    std::uint32_t m_samplesWithoutField{0}; ///< In a row, up to DRIFTING_SAMPLES
    /** @brief Why the last field was refused; NONE when none came since the last one accepted */
    FieldResult m_refusal{FieldResult::NONE};
    /** @brief What was logged since the IMU is MEASURING: the next ones are not (CPP-18) */
    bool m_isNotFiniteLogged{false};
    bool m_isNoGravityLogged{false};
    /** @brief The same, since the last start */
    bool m_isNoNumberLogged{false};
    std::uint32_t m_gathered{0};         ///< The samples gathered for the start
    imu::Vector3 m_accelerations;        ///< Their sum, in m/s^2
    std::optional<imu::Vector3> m_field; ///< The last field since the start began
};

} // namespace quadrille::attitude
