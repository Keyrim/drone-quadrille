#include "sim/services/sim_baro_backend.hpp"

#include "baro/constants/baro_timings.hpp"
#include "baro/models/baro_data.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/types/baro_event.hpp"
#include "baro/types/baro_state.hpp"
#include "capture_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "recording_baro_listener.hpp"
#include "silent_telemetry.hpp"
#include "sim/services/step_active_object.hpp"

#include <gtest/gtest.h>

#include <act_timer/manual_timer_manager.hpp>

#include <vector>

namespace quadrille::sim
{
namespace
{

    using baro::BaroState;

    constexpr float PRESSURE = 101'325.0F;
    constexpr float OTHER_PRESSURE = 101'000.0F;

    /** @brief The backend under the manager of the board, in the thread of the test */
    class SimBaroBackendTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_diag.init());
            ASSERT_TRUE(m_manager.init());
            m_events.start(m_manager);
            m_events.runUntilIdle();
        }

        /** @brief The simulation moves on to the next read */
        void nextRead()
        {
            m_logical.advance(baro::READ_PERIOD);
            m_events.runUntilIdle();
        }

        /** @brief The data told that have a pressure */
        [[nodiscard]] std::vector<baro::BaroData> samples() const
        {
            std::vector<baro::BaroData> samples;
            for (const baro::BaroData &data : m_listener.data)
            {
                if (data.measures.pressure.has_value())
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
        baro::RecordingBaroListener m_listener;
        SimBaroBackend m_backend;
        StepActiveObject<baro::BaroEvent, baro::BaroManager::QUEUE_CAPACITY> m_events;
        telemetry::SilentTelemetry m_telemetry{m_diag};
        baro::BaroManager m_manager{{.system = m_system, .logical = m_logical},
                                    m_diag,
                                    m_telemetry.root(),
                                    m_events,
                                    m_backend,
                                    m_listener};
    };

    TEST_F(SimBaroBackendTest, AReadGivesTheLastPressure)
    {
        m_backend.givePressure(OTHER_PRESSURE);
        m_backend.givePressure(PRESSURE);

        nextRead();

        ASSERT_EQ(samples().size(), 1U);
        EXPECT_EQ(samples().front().state, BaroState::MEASURING);
        EXPECT_EQ(samples().front().time, m_logical.now());
        EXPECT_FLOAT_EQ(samples().front().measures.pressure.value_or(0.0F), PRESSURE);
        EXPECT_FALSE(samples().front().measures.temperature.has_value());
    }

    TEST_F(SimBaroBackendTest, StaysStartingUntilTheFirstPressure)
    {
        nextRead();
        nextRead();
        ASSERT_FALSE(m_listener.data.empty());
        EXPECT_EQ(m_listener.data.back().state, BaroState::STARTING);
        EXPECT_TRUE(samples().empty());

        m_backend.givePressure(PRESSURE);
        nextRead();

        ASSERT_EQ(samples().size(), 1U);
        EXPECT_EQ(m_listener.data.back().state, BaroState::MEASURING);
    }

} // namespace
} // namespace quadrille::sim
