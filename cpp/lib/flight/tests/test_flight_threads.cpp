#include "attitude_rig.hpp"
#include "beat.hpp"
#include "flight/models/flight_data.hpp"
#include "flight/services/abs_flight_listener.hpp"
#include "flight/services/flight_inbox.hpp"
#include "flight/services/flight_manager.hpp"
#include "flight/types/flight_event.hpp"
#include "flight/types/flight_state.hpp"
#include "imu/types/imu_state.hpp"
#include "rc/models/rc_switches.hpp"
#include "rc/types/rc_state.hpp"

#include <gtest/gtest.h>

#include <act_ao/active_object.hpp>
#include <act_foundation/logger/logs_level.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <atomic>
#include <chrono>
#include <functional>
#include <thread>

namespace quadrille::flight
{
namespace
{

    using rc::RcState;

    /** @brief The switches off, then the arm switch on, the throttle down */
    constexpr rc::RcSwitches OFF{.armed = false, .angle = false, .isThrottleLow = true};
    constexpr rc::RcSwitches ON{.armed = true, .angle = false, .isThrottleLow = true};

    /** @brief The longest wait for a thread, on a loaded machine: longer, it does nothing */
    constexpr std::chrono::seconds LONGEST_WAIT{10};

    /** @brief Wait for a condition
     *  @return Whether it came, within LONGEST_WAIT */
    [[nodiscard]] bool waitUntil(const std::function<bool()> &condition)
    {
        const auto deadline = std::chrono::steady_clock::now() + LONGEST_WAIT;
        while (!condition())
        {
            if (std::chrono::steady_clock::now() >= deadline)
            {
                return false;
            }
            std::this_thread::yield();
        }
        return true;
    }

    /** @brief Told in the thread of flight, which it makes late when the test asks */
    class LateListener final : public AbsFlightListener
    {
      public:
        void onFlightData(const FlightData &data) override
        {
            const bool hasArmed = data.state == FlightState::ARMED;
            isArmed.store(hasArmed);
            while (hasArmed && isHeld.load())
            {
                std::this_thread::yield();
            }
        }

        std::atomic<bool> isArmed{false}; ///< What was told last
        std::atomic<bool> isHeld{false};  ///< Whether flight waits once it has armed
    };

    /** @brief flight in the thread of its object, the control loop in its own; the test is rc */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class FlightThreadsTest : public testing::Test
    {
      protected:
        void SetUp() override
        {
            m_rig.start();
            // The sink of the tests takes the lines of one thread only.
            m_rig.diag.rootLogger().setLevel(act::foundation::LogsLevel::NONE);
            m_rig.tellAttitudeTo(m_inbox);
            ASSERT_TRUE(m_flight.init());
            m_events.start(m_flight);
            m_rig.readyAt(0.0F);
            m_flight.onRcSwitches({.state = RcState::RECEIVING, .time = {}, .switches = {}});
        }

        void TearDown() override
        {
            // Before the manager, its handler, is destroyed.
            m_listener.isHeld.store(false);
            m_events.stop();
        }

        /** @brief rc tells the switches of a frame */
        void frame(const rc::RcSwitches &switches)
        {
            m_flight.onRcSwitches({.state = RcState::RECEIVING, .time = {}, .switches = switches});
        }

        /** @brief A turn of the control loop; the attitude is lost, then READY again, when the test
         *         asks */
        void turn()
        {
            if (m_isLossAsked.load())
            {
                m_rig.imuIs(imu::ImuState::LOST);
                m_rig.readyAt(0.0F);
                m_isLossAsked.store(false);
            }
            m_rig.still(1);
            std::this_thread::yield();
        }

        /** @brief The fresh gesture
         *  @return Whether the drone is armed, within LONGEST_WAIT */
        [[nodiscard]] bool arms()
        {
            frame(OFF);
            frame(ON);
            return waitUntil([this] { return m_listener.isArmed.load(); });
        }

        /** @brief The attitude is lost, then READY again
         *  @return Whether the drone is disarmed then, within LONGEST_WAIT */
        [[nodiscard]] bool disarmsOnALoss()
        {
            m_isLossAsked.store(true);
            const bool isOver = waitUntil([this] { return !m_isLossAsked.load(); });
            m_listener.isHeld.store(false);
            return isOver && waitUntil([this] { return !m_listener.isArmed.load(); });
        }

        /** @brief Frames with the switch still on, a whole turn of the loop after each
         *  @return Whether the motors are cut after each */
        [[nodiscard]] bool staysCut(const Beat &loop)
        {
            constexpr int FRAMES = 3;
            bool isCut = true;
            for (int k = 0; k < FRAMES; ++k)
            {
                frame(ON);
                loop.waitForAWholeTurn();
                isCut = isCut && m_rig.motor.isCut();
            }
            return isCut;
        }

        AttitudeRig m_rig;
        LateListener m_listener;
        act::ao::ActiveObject<FlightEvent, FlightManager::QUEUE_CAPACITY> m_events;
        FlightInbox m_inbox{m_rig.motor, m_events};
        act::timer::ManualTimerManager m_clock; ///< Never moved: no timer fires
        FlightManager m_flight{{.system = m_clock, .logical = m_clock},
                               m_rig.diag,
                               m_rig.telemetry.root(),
                               m_rig.attitude,
                               m_rig.motor,
                               m_inbox,
                               m_listener};
        std::atomic<bool> m_isLossAsked{false}; ///< Until the control loop has made it
    };

    TEST_F(FlightThreadsTest, ALossThatEndsLeavesTheMotorsCut)
    {
        constexpr int FLIGHTS = 1'000;
        const Beat loop{[this] { turn(); }};

        for (int k = 0; k < FLIGHTS; ++k)
        {
            // Late once in two: the loss is over before flight looks. Else, the two race.
            m_listener.isHeld.store(k % 2 == 0);
            ASSERT_TRUE(arms()) << "flight " << k;
            ASSERT_TRUE(disarmsOnALoss()) << "flight " << k;
            ASSERT_TRUE(staysCut(loop)) << "flight " << k;
        }

        EXPECT_EQ(m_events.refusedCount(), 0U);
    }

} // namespace
} // namespace quadrille::flight
