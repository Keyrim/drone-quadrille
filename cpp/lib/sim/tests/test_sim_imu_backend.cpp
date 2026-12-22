#include "sim/services/sim_imu_backend.hpp"

#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/models/vector3.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/types/compass_state.hpp"
#include "imu/types/imu_event.hpp"
#include "imu/types/imu_state.hpp"
#include "recording_imu_listener.hpp"
#include "sim/services/step_active_object.hpp"

#include <gtest/gtest.h>

#include <act_timer/manual_timer_manager.hpp>

#include <chrono>
#include <cstddef>
#include <vector>

namespace quadrille::sim
{
namespace
{

    using imu::CompassState;
    using imu::ImuState;
    using imu::Vector3;
    using std::chrono_literals::operator""ms;

    constexpr Vector3 RATE{.x = 0.1F, .y = -0.2F, .z = 0.3F};
    constexpr Vector3 ACCELERATION{.x = 1.0F, .y = 2.0F, .z = 9.8F};
    constexpr Vector3 FIELD{.x = 1.0F, .y = 21.0F, .z = -42.0F};

    /** @brief The backend under the manager of the board, in the thread of the test */
    class SimImuBackendTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_manager.init());
            m_events.start(m_manager);
        }

        /** @brief A step of the simulation with a sample, a millisecond after the last one */
        void step(const Vector3 &rate = RATE)
        {
            m_logical.advance(1ms);
            m_backend.giveSample({.angularRate = rate, .acceleration = ACCELERATION});
            m_events.runUntilIdle();
        }

        /** @brief The samples told, without the changes of state */
        [[nodiscard]] std::vector<imu::ImuData> samples() const
        {
            std::vector<imu::ImuData> samples;
            for (const imu::ImuData &data : m_listener.data)
            {
                if (data.measures.angularRate.has_value())
                {
                    samples.push_back(data);
                }
            }
            return samples;
        }

        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{{.system = m_system, .logical = m_logical}, m_sink};
        imu::RecordingImuListener m_listener;
        SimImuBackend m_backend;
        StepActiveObject<imu::ImuEvent, imu::ImuManager::QUEUE_CAPACITY> m_events;
        imu::ImuManager m_manager{{.system = m_system, .logical = m_logical},
                                  m_diag,
                                  m_events,
                                  m_backend,
                                  m_listener,
                                  imu::ImuConfig{}};
    };

    TEST_F(SimImuBackendTest, MeasuresFromTheFirstStepAfterItsStart)
    {
        // The start: probed and configured in one step, with no sample yet.
        m_events.runUntilIdle();
        ASSERT_EQ(m_listener.data.size(), 1U);
        EXPECT_EQ(m_listener.data.back().state, ImuState::STARTING);

        step();

        ASSERT_EQ(samples().size(), 1U);
        EXPECT_EQ(samples().front().state, ImuState::MEASURING);
        EXPECT_EQ(samples().front().time, m_logical.now());
        EXPECT_EQ(m_manager.missedSamples(), 0U);
    }

    TEST_F(SimImuBackendTest, TheValuesAreThoseGiven)
    {
        m_events.runUntilIdle();

        step();

        ASSERT_EQ(samples().size(), 1U);
        const imu::ImuMeasures measures = samples().front().measures;
        ASSERT_TRUE(measures.angularRate.has_value() && measures.acceleration.has_value());
        EXPECT_FLOAT_EQ(measures.angularRate->x, RATE.x);
        EXPECT_FLOAT_EQ(measures.angularRate->y, RATE.y);
        EXPECT_FLOAT_EQ(measures.angularRate->z, RATE.z);
        EXPECT_FLOAT_EQ(measures.acceleration->x, ACCELERATION.x);
        EXPECT_FLOAT_EQ(measures.acceleration->y, ACCELERATION.y);
        EXPECT_FLOAT_EQ(measures.acceleration->z, ACCELERATION.z);
    }

    TEST_F(SimImuBackendTest, EachSampleIsReadOnce)
    {
        constexpr int steps = 100;
        m_events.runUntilIdle();

        for (int k = 0; k < steps; ++k)
        {
            step({.x = static_cast<float>(k)});
        }

        const std::vector<imu::ImuData> told = samples();
        ASSERT_EQ(told.size(), static_cast<std::size_t>(steps));
        for (int k = 0; k < steps; ++k)
        {
            EXPECT_FLOAT_EQ(told[static_cast<std::size_t>(k)].measures.angularRate->x,
                            static_cast<float>(k));
        }
        EXPECT_EQ(m_manager.missedSamples(), 0U);
    }

    TEST_F(SimImuBackendTest, AReadIsATurnOfTheCompassOnlyWhenAFieldCame)
    {
        m_events.runUntilIdle();
        step();
        EXPECT_TRUE(m_listener.compass.empty());

        m_backend.giveField(FIELD);
        // The compass is read with the next sample.
        EXPECT_TRUE(m_listener.compass.empty());
        step();
        step();

        ASSERT_EQ(m_listener.compass.size(), 1U);
        const imu::CompassData &compass = m_listener.compass.front();
        EXPECT_EQ(compass.state, CompassState::MEASURING);
        ASSERT_TRUE(compass.magneticField.has_value());
        EXPECT_FLOAT_EQ(compass.magneticField->x, FIELD.x);
        EXPECT_FLOAT_EQ(compass.magneticField->y, FIELD.y);
        EXPECT_FLOAT_EQ(compass.magneticField->z, FIELD.z);
    }

    TEST_F(SimImuBackendTest, AFieldThatNoReadTookIsReplacedByTheNext)
    {
        m_events.runUntilIdle();

        m_backend.giveField(FIELD);
        m_backend.giveField({.x = 5.0F});
        step();

        ASSERT_EQ(m_listener.compass.size(), 1U);
        ASSERT_TRUE(m_listener.compass.front().magneticField.has_value());
        EXPECT_FLOAT_EQ(m_listener.compass.front().magneticField->x, 5.0F);
    }

    TEST_F(SimImuBackendTest, ASampleGivenBeforeTheStartIsIgnored)
    {
        SimImuBackend alone;

        alone.giveSample({.angularRate = RATE, .acceleration = ACCELERATION});

        EXPECT_FALSE(alone.measures().angularRate.has_value());
    }

} // namespace
} // namespace quadrille::sim
