#include "flight/models/flight_data.hpp"
#include "flight/types/flight_state.hpp"
#include "hmi/services/hmi_manager.hpp"
#include "led/services/led_manager.hpp"
#include "led/types/led_event.hpp"
#include "recording_led_backend.hpp"

#include <act_ao/manual_active_object.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <chrono>

namespace quadrille::hmi
{
namespace
{

    using flight::FlightData;
    using flight::FlightState;

    /** @brief How long a fast flash lasts, and half of a flash of a group; not read from led */
    constexpr std::chrono::milliseconds FAST_FLASH_TIME{50};

    /** @brief hmi over the true led, a LED that the test looks at, and a clock that it moves */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class HmiManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_led.init());
            m_events.start(m_led);
            ASSERT_TRUE(m_manager.init());
        }

        /** @brief Tell a state, as flight does, and let the thread of led take it */
        void tell(const FlightData &data)
        {
            m_manager.onFlightData(data);
            m_events.runUntilIdle();
        }

        /** @brief Let the time of a fast flash pass: half of that of a flash of a group */
        void waitAFastFlash()
        {
            m_clock.advance(FAST_FLASH_TIME);
            m_events.runUntilIdle();
        }

        act::timer::ManualTimerManager m_clock;
        act::ao::ManualActiveObject<led::LedEvent> m_events{led::LedManager::QUEUE_CAPACITY};
        led::RecordingLedBackend m_backend;
        led::LedManager m_led{{.system = m_clock, .logical = m_clock}, m_events, m_backend};
        HmiManager m_manager{m_led};
    };

    TEST_F(HmiManagerTest, PlaysTheSequenceOfTheState)
    {
        tell({.state = FlightState::READY, .missing = {}});
        EXPECT_TRUE(m_backend.isOn);
        waitAFastFlash();
        EXPECT_TRUE(m_backend.isOn);

        tell({.state = FlightState::ARMED, .missing = {}});
        EXPECT_TRUE(m_backend.isOn);
        waitAFastFlash();
        EXPECT_FALSE(m_backend.isOn);
    }

} // namespace
} // namespace quadrille::hmi
