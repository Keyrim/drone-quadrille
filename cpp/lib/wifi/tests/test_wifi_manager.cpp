#include "capture_log_sink.hpp"
#include "fake_wifi_driver.hpp"
#include "manual_clock_driver.hpp"

#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"
#include "wifi/models/wifi_status.hpp"
#include "wifi/services/abs_wifi_listener.hpp"
#include "wifi/services/wifi_manager.hpp"
#include "wifi/types/wifi_state.hpp"

#include <act_foundation/pointer_callback.hpp>
#include <act_timer/manual_timer_manager.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

namespace quadrille::wifi
{
namespace
{

    /** @brief An action that a timer manager runs once, at one of its hooks */
    using Action = act::foundation::PointerCallback<>;

    constexpr std::uint32_t ADDRESS = 0xC0A8012A; // 192.168.1.42
    constexpr std::int8_t RSSI = -55;
    constexpr std::uint8_t CHANNEL = 6;
    constexpr std::uint16_t NOT_AUTHENTICATED = 201;
    constexpr std::uint16_t AUTH_EXPIRED = 15;
    constexpr int RUN_LENGTH = 5;
    constexpr const char *SSID = "bench";
    constexpr const char *PASSWORD = "s3cret pass;word";

    /** @brief A listener that keeps the statuses it is told */
    class RecordingListener : public AbsWifiListener
    {
      public:
        virtual ~RecordingListener() = default;

        void onWifiChanged(const WifiStatus &status) override
        {
            statuses.push_back(status);
        }

        std::vector<WifiStatus> statuses;
    };

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class WifiManagerTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            ASSERT_TRUE(m_time.init());
            ASSERT_TRUE(m_diag.init());
        }

        /** @brief Count the lines of the log that hold a text */
        [[nodiscard]] std::size_t linesWith(const std::string &text) const
        {
            std::size_t count = 0;
            for (const std::string &line : m_sink.lines)
            {
                count += line.find(text) != std::string::npos ? 1 : 0;
            }
            return count;
        }

        /** @brief The clocks of diag only, which reads the time of the old TimeManager */
        time::ManualClockDriver m_diagSystem;
        time::ManualClockDriver m_diagLogical;
        time::TimeManager m_time{m_diagSystem, m_diagLogical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_time, m_sink};
        act::timer::ManualTimerManager m_system;
        act::timer::ManualTimerManager m_logical;
        time::Clocks m_clocks{.system = m_system, .logical = m_logical};
        FakeWifiDriver m_driver;
        RecordingListener m_first;
        RecordingListener m_second;
        WifiManager m_manager{m_clocks, m_diag, m_driver, {.ssid = SSID, .password = PASSWORD}};
    };

    TEST_F(WifiManagerTest, AnEmptySsidLeavesTheWifiOff)
    {
        WifiManager manager{m_clocks, m_diag, m_driver, {.ssid = "", .password = PASSWORD}};

        EXPECT_TRUE(manager.init());

        EXPECT_EQ(manager.status().state, WifiState::OFF);
        EXPECT_EQ(m_driver.starts, 0U);
        EXPECT_TRUE(m_driver.joins.empty());
        ASSERT_EQ(m_sink.lines.size(), 1U);
        EXPECT_NE(m_sink.lines[0].find("ERROR"), std::string::npos);
    }

    TEST_F(WifiManagerTest, InitStartsTheDriverAndJoins)
    {
        EXPECT_TRUE(m_manager.init());

        EXPECT_EQ(m_driver.starts, 1U);
        ASSERT_EQ(m_driver.joins.size(), 1U);
        EXPECT_EQ(m_driver.joins[0].ssid, SSID);
        EXPECT_EQ(m_driver.joins[0].password, PASSWORD);
        EXPECT_EQ(m_manager.status().state, WifiState::JOINING);
    }

    TEST_F(WifiManagerTest, AnAddressMakesItConnected)
    {
        ASSERT_EQ(m_manager.addListener(m_first), WifiManager::AddListenerResult::OK);
        ASSERT_EQ(m_manager.addListener(m_second), WifiManager::AddListenerResult::OK);
        ASSERT_TRUE(m_manager.init());

        m_driver.connected(ADDRESS, RSSI, CHANNEL);

        const WifiStatus status = m_manager.status();
        EXPECT_EQ(status.state, WifiState::CONNECTED);
        EXPECT_EQ(status.ipv4, ADDRESS);
        EXPECT_EQ(status.rssi, RSSI);
        EXPECT_EQ(status.channel, CHANNEL);
        // JOINING from init(), then CONNECTED: each listener told once of each.
        ASSERT_EQ(m_first.statuses.size(), 2U);
        ASSERT_EQ(m_second.statuses.size(), 2U);
        EXPECT_EQ(m_first.statuses[0].state, WifiState::JOINING);
        EXPECT_EQ(m_first.statuses[1].state, WifiState::CONNECTED);
        EXPECT_EQ(m_first.statuses[1].ipv4, ADDRESS);
        EXPECT_EQ(m_second.statuses[1].channel, CHANNEL);
        EXPECT_EQ(linesWith("INFO"), 2U); // joining, then connected
        ASSERT_EQ(linesWith("192.168.1.42"), 1U);
        for (const std::string &line : m_sink.lines)
        {
            if (line.find("192.168.1.42") != std::string::npos)
            {
                EXPECT_NE(line.find("INFO"), std::string::npos);
            }
        }
        EXPECT_EQ(linesWith(PASSWORD), 0U);
        EXPECT_EQ(linesWith("s3cret"), 0U);
    }

    TEST_F(WifiManagerTest, ADisconnectionJoinsAgainAfterTheDelay)
    {
        ASSERT_TRUE(m_manager.init());
        m_driver.connected(ADDRESS, RSSI, CHANNEL);
        ASSERT_EQ(m_driver.joins.size(), 1U);

        m_driver.disconnected(NOT_AUTHENTICATED);

        EXPECT_EQ(m_manager.status().state, WifiState::JOINING);
        EXPECT_EQ(m_manager.status().ipv4, 0U);
        m_system.advance(WifiManager::RECONNECT_DELAY - std::chrono::milliseconds(1));
        EXPECT_EQ(m_driver.joins.size(), 1U);
        m_system.advance(std::chrono::milliseconds(1));
        EXPECT_EQ(m_driver.joins.size(), 2U);
        EXPECT_EQ(m_driver.joins[1].ssid, SSID);
    }

    TEST_F(WifiManagerTest, ARejoinCallOfAStartStoppedSinceAsksNoJoin)
    {
        ASSERT_TRUE(m_manager.init());
        m_driver.connected(ADDRESS, RSSI, CHANNEL);
        m_driver.disconnected(NOT_AUTHENTICATED);
        ASSERT_EQ(m_driver.joins.size(), 1U);
        // The pass has taken the call when the address comes, which stops the rejoin.
        m_system.beforeNextCall(Action::Of([this] { m_driver.connected(ADDRESS, RSSI, CHANNEL); }));

        m_system.advance(WifiManager::RECONNECT_DELAY);

        EXPECT_EQ(m_driver.joins.size(), 1U);
        EXPECT_EQ(m_manager.status().state, WifiState::CONNECTED);
    }

    TEST_F(WifiManagerTest, AFailedJoinIsTriedAgainForEver)
    {
        ASSERT_TRUE(m_manager.init());

        for (std::size_t i = 0; i < 3; ++i)
        {
            m_driver.disconnected(NOT_AUTHENTICATED);
            m_system.advance(WifiManager::RECONNECT_DELAY);
        }

        EXPECT_EQ(m_driver.joins.size(), 4U);
        EXPECT_EQ(m_manager.status().state, WifiState::JOINING);
    }

    TEST_F(WifiManagerTest, TheSameFailureIsLoggedOncePerRun)
    {
        ASSERT_TRUE(m_manager.init());
        m_sink.lines.clear();

        for (int i = 0; i < RUN_LENGTH; ++i)
        {
            m_driver.disconnected(NOT_AUTHENTICATED);
            m_system.advance(WifiManager::RECONNECT_DELAY);
        }
        EXPECT_EQ(m_sink.lines.size(), 1U);

        m_driver.disconnected(AUTH_EXPIRED);
        EXPECT_EQ(m_sink.lines.size(), 2U);

        m_driver.connected(ADDRESS, RSSI, CHANNEL);
        const std::size_t afterConnected = m_sink.lines.size();
        m_driver.disconnected(NOT_AUTHENTICATED);
        EXPECT_EQ(m_sink.lines.size(), afterConnected + 1);
    }

    TEST_F(WifiManagerTest, AnAddressLostGoesBackToJoining)
    {
        ASSERT_EQ(m_manager.addListener(m_first), WifiManager::AddListenerResult::OK);
        ASSERT_TRUE(m_manager.init());
        m_driver.connected(ADDRESS, RSSI, CHANNEL);

        m_driver.addressLost();

        EXPECT_EQ(m_manager.status().state, WifiState::JOINING);
        ASSERT_EQ(m_first.statuses.size(), 3U);
        EXPECT_EQ(m_first.statuses[2].state, WifiState::JOINING);
        m_system.advance(WifiManager::RECONNECT_DELAY * 2);
        EXPECT_EQ(m_driver.joins.size(), 1U);
    }

    TEST_F(WifiManagerTest, ADisconnectionAfterAnAddressLostIsTheNetworkLost)
    {
        ASSERT_TRUE(m_manager.init());
        m_driver.connected(ADDRESS, RSSI, CHANNEL);
        m_driver.addressLost();
        m_sink.lines.clear();

        m_driver.disconnected(NOT_AUTHENTICATED);

        ASSERT_EQ(m_sink.lines.size(), 1U);
        EXPECT_EQ(linesWith("the join failed"), 0U);
        EXPECT_EQ(linesWith("the network is lost"), 1U);
    }

    TEST_F(WifiManagerTest, AReaderNeverSeesAMixOfTwoStatuses)
    {
        constexpr std::uint32_t ROUNDS = 200000;
        constexpr std::uint32_t BASE = 0x0A000000;
        constexpr std::uint32_t RSSI_RANGE = 100;
        constexpr std::uint32_t CHANNEL_RANGE = 13;
        ASSERT_TRUE(m_manager.init());
        std::atomic<bool> done{false};

        std::thread driver([this, &done] {
            for (std::uint32_t i = 0; i < ROUNDS; ++i)
            {
                m_driver.connected(BASE + i,
                                   static_cast<std::int8_t>(-1 - static_cast<int>(i % RSSI_RANGE)),
                                   static_cast<std::uint8_t>(1 + (i % CHANNEL_RANGE)));
                m_driver.disconnected(NOT_AUTHENTICATED);
            }
            done.store(true);
        });

        std::size_t mixes = 0;
        std::size_t connectedSeen = 0;
        while (!done.load())
        {
            const WifiStatus status = m_manager.status();
            if (status.state == WifiState::CONNECTED)
            {
                const std::uint32_t i = status.ipv4 - BASE;
                const bool consistent =
                    status.rssi ==
                        static_cast<std::int8_t>(-1 - static_cast<int>(i % RSSI_RANGE)) &&
                    status.channel == static_cast<std::uint8_t>(1 + (i % CHANNEL_RANGE));
                mixes += consistent ? 0 : 1;
                ++connectedSeen;
            }
            else
            {
                const bool zero = status.ipv4 == 0 && status.rssi == 0 && status.channel == 0;
                mixes += zero ? 0 : 1;
            }
        }
        driver.join();

        EXPECT_EQ(mixes, 0U);
        EXPECT_GT(connectedSeen, 0U);
    }

    TEST_F(WifiManagerTest, AThirdListenerIsRefused)
    {
        RecordingListener third;

        EXPECT_EQ(m_manager.addListener(m_first), WifiManager::AddListenerResult::OK);
        EXPECT_EQ(m_manager.addListener(m_second), WifiManager::AddListenerResult::OK);
        EXPECT_EQ(m_manager.addListener(third), WifiManager::AddListenerResult::FULL);
    }

    TEST_F(WifiManagerTest, ADriverThatFailsToStartFailsInit)
    {
        ASSERT_EQ(m_manager.addListener(m_first), WifiManager::AddListenerResult::OK);
        m_driver.startResult = AbsWifiDriver::StartResult::FAILED;

        EXPECT_FALSE(m_manager.init());

        EXPECT_EQ(m_manager.status().state, WifiState::OFF);
        EXPECT_TRUE(m_driver.joins.empty());
        // The driver logs why it failed (CPP-18), the manager does not log it again.
        EXPECT_EQ(linesWith("ERROR"), 0U);
        // JOINING before the driver starts, then OFF once it failed.
        ASSERT_EQ(m_first.statuses.size(), 2U);
        EXPECT_EQ(m_first.statuses[0].state, WifiState::JOINING);
        EXPECT_EQ(m_first.statuses[1].state, WifiState::OFF);
    }

} // namespace
} // namespace quadrille::wifi
