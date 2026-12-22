#pragma once

#include "attitude_estimation/services/attitude_filter.hpp"
#include "attitude_estimation/types/attitude_state.hpp"
#include "attitude_estimation/types/heading_state.hpp"
#include "diag/services/logger.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/types/imu_state.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>

#include <cstdint>
#include <optional>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::attitude_estimation
{

class AbsAttitudeListener;

/**
 * @brief The attitude of the drone, made from each sample of imu, and told to one listener in the
 *        same call
 * @note No thread and no timer: everything runs in the calls of imu, one at a time. What expires is
 *       counted in samples.
 */
class AttitudeManager : public act::foundation::AbsManager, public imu::AbsImuListener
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
     * @param diag The logs; must outlive the manager
     * @param listener Told the attitude; must outlive the manager
     */
    AttitudeManager(diag::DiagManager &diag, AbsAttitudeListener &listener);

    /** @brief Nothing special */
    ~AttitudeManager() override = default;

  public:
    /**
     * @brief Nothing to start: the calls of imu do everything
     * @return true
     */
    bool init() override;

    /**
     * @brief Take a sample of the IMU, or a change of its state, and tell the attitude it makes
     * @note A sample that is not finite is taken as one without values: a single one would stay in
     *       the orientation for good.
     * @param data The data of imu
     */
    void onImuData(const imu::ImuData &data) override;

    /**
     * @brief Take a turn of the compass: a field accepted corrects the heading, told at the next
     *        sample
     * @param data The data of the compass
     */
    void onCompassData(const imu::CompassData &data) override;

    /**
     * @brief Get what the filter learnt of the offset of the gyroscope since the last start
     * @note From a call of the listener, or from the thread of the object of imu.
     * @return The offset, in rad/s, in the axes of the drone
     */
    [[nodiscard]] imu::Vector3 learntOffset() const;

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
    AbsAttitudeListener &m_listener;
    AttitudeFilter m_filter;
    /** @brief The state last told, none before the first call of imu */
    std::optional<AttitudeState> m_state;
    HeadingState m_heading{HeadingState::DRIFTING};
    /** @brief The last state of the IMU, none before its first call */
    std::optional<imu::ImuState> m_imuState;
    /** @brief The time of the last sample with values: the next one turns from there */
    act::os::Clock::time_point m_lastTime;
    std::uint32_t m_samplesWithoutField{0}; ///< In a row, up to DRIFTING_SAMPLES
    /** @brief Why the last field was refused; NONE when none came since the last one accepted */
    AttitudeFilter::FieldResult m_refusal{AttitudeFilter::FieldResult::NONE};
    /** @brief What was logged since the IMU is MEASURING: the next ones are not (CPP-18) */
    bool m_isNotFiniteLogged{false};
    bool m_isNoGravityLogged{false};
    std::uint32_t m_gathered{0};         ///< The samples gathered for the start
    imu::Vector3 m_accelerations;        ///< Their sum, in m/s^2
    std::optional<imu::Vector3> m_field; ///< The last field since the start began
};

} // namespace quadrille::attitude_estimation
