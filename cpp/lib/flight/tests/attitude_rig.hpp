#pragma once

#include "attitude/models/attitude_data.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_estimator.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "esc/services/esc_manager.hpp"
#include "fake_esc_backend.hpp"
#include "imu/models/vector3.hpp"
#include "imu/types/imu_state.hpp"
#include "made_up_imu.hpp"
#include "motor/services/motor_manager.hpp"
#include "recording_telemetry.hpp"

#include <gtest/gtest.h>

#include <act_ao/manual_active_object.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numbers>
#include <string_view>
#include <vector>

namespace quadrille::flight
{

/**
 * @brief The true attitude, motor and esc, for the tests: the test plays imu and the ESC, and each
 *        turn of the loop is made in its thread
 * @note Allocates: on the laptop only.
 */
class AttitudeRig
{
  public:
    AttitudeRig() = default;
    ~AttitudeRig() = default;
    AttitudeRig(const AttitudeRig &) = delete;
    AttitudeRig(AttitudeRig &&) = delete;
    AttitudeRig &operator=(const AttitudeRig &) = delete;
    AttitudeRig &operator=(AttitudeRig &&) = delete;

    /** @brief Start all of it, in its order */
    void start()
    {
        ASSERT_TRUE(diag.init());
        ASSERT_TRUE(esc.init());
        ASSERT_TRUE(motor.init());
        ASSERT_TRUE(attitude.init());
        m_events.start(attitude);
    }

    /** @brief Have a listener told what attitude tells, from now on; nobody is before */
    void tellAttitudeTo(attitude::AbsAttitudeListener &listener)
    {
        m_listener.next = &listener;
    }

    /** @brief imu tells a new state, and the loop makes its turn */
    void imuIs(imu::ImuState state)
    {
        attitude.onImuData(m_imu.change(state));
        turn();
    }

    /** @brief Samples of the IMU, a millisecond and a turn of the loop each */
    void samples(std::uint32_t count, const imu::Vector3 &rate, const imu::Vector3 &acceleration)
    {
        for (std::uint32_t k = 0; k < count; ++k)
        {
            attitude.onImuData(m_imu.sample(rate, acceleration));
            turn();
        }
    }

    /** @brief Samples of a still and level drone */
    void still(std::uint32_t count)
    {
        samples(count, {}, attitude::LEVEL_UP);
    }

    /** @brief The IMU starts again on a still drone, its right side down by an angle: READY */
    void readyAt(float degrees)
    {
        constexpr float HALF_TURN = 180.0F;
        const float angle = degrees * std::numbers::pi_v<float> / HALF_TURN;
        const float gravity = attitude::LEVEL_UP.z;
        imuIs(imu::ImuState::STARTING);
        imuIs(imu::ImuState::MEASURING);
        samples(attitude::AttitudeEstimator::START_SAMPLES,
                {},
                {.x = 0.0F, .y = gravity * std::sin(angle), .z = gravity * std::cos(angle)});
        ASSERT_EQ(attitude.lastAttitude().state, attitude::AttitudeState::READY);
    }

    /** @return The values that a group published last, for the next sample of a still drone; none
     *          if it published nothing for it */
    [[nodiscard]] std::vector<float> publishedNext(std::string_view group)
    {
        const std::size_t before = telemetry.samplesOf(group).size();
        still(1);
        const std::vector<telemetry::PublishedSample> after = telemetry.samplesOf(group);
        return after.size() == before ? std::vector<float>{} : after.back().values;
    }

    std::function<void()> afterTurn; ///< Run once each turn of the loop is over, if set

  private:
    /** @brief The loop takes what imu told */
    void turn()
    {
        m_events.runUntilIdle();
        if (afterTurn)
        {
            afterTurn();
        }
    }

    /** @brief The listener of attitude, made before the one that a test may give */
    struct Relay final : public attitude::AbsAttitudeListener
    {
        void onAttitude(const attitude::AttitudeData &data) override
        {
            if (next != nullptr)
            {
                next->onAttitude(data);
            }
        }

        attitude::AbsAttitudeListener *next{nullptr}; ///< Told in turn; nullptr for nobody
    };

    act::timer::ManualTimerManager m_clock; ///< Never moved: no timer fires

  public:
    diag::CaptureLogSink sink; ///< The lines of the logs
    diag::DiagManager diag{{.system = m_clock, .logical = m_clock}, sink};
    telemetry::RecordingTelemetry telemetry{diag}; ///< The samples published, once turned on
    esc::FakeEscBackend backend;                   ///< What the ESC is sent
    esc::EscManager esc{diag, backend};
    /** @brief On the curve 0, a command is a thrust */
    motor::MotorManager motor{diag, esc, {.curve = 0.0F}};

  private:
    act::ao::ManualActiveObject<attitude::AttitudeEvent> m_events{
        attitude::AttitudeManager::QUEUE_CAPACITY};
    attitude::ComplementaryFilter m_filter;
    Relay m_listener;
    attitude::MadeUpImu m_imu;

  public:
    attitude::AttitudeManager attitude{{.system = m_clock, .logical = m_clock},
                                       diag,
                                       telemetry.root(),
                                       motor,
                                       m_filter,
                                       m_events,
                                       m_listener};
};

} // namespace quadrille::flight
