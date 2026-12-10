#include "capture_log_sink.hpp"
#include "fake_wifi_driver.hpp"
#include "manual_clock_driver.hpp"

#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "wifi/models/wifi_status.hpp"
#include "wifi/services/abs_wifi_listener.hpp"
#include "wifi/services/wifi_manager.hpp"
#include "wifi/types/wifi_state.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace quadrille::wifi
{
namespace
{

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

        time::ManualClockDriver m_system;
        time::ManualClockDriver m_logical;
        time::TimeManager m_time{m_system, m_logical};
        diag::CaptureLogSink m_sink;
        diag::DiagManager m_diag{m_time, m_sink};
        FakeWifiDriver m_driver;
        RecordingListener m_first;
        RecordingListener m_second;
        WifiManager m_manager{m_time, m_diag, m_driver, {.ssid = SSID, .password = PASSWORD}};
    };

    TEST_F(WifiManagerTest, AnEmptySsidLeavesTheWifiOff)
    {
        WifiManager manager{m_time, m_diag, m_driver, {.ssid = "", .password = PASSWORD}};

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
        ASSERT_EQ(m_first.statuses.size(), 1U);
        ASSERT_EQ(m_second.statuses.size(), 1U);
        EXPECT_EQ(m_first.statuses[0].state, WifiState::CONNECTED);
        EXPECT_EQ(m_first.statuses[0].ipv4, ADDRESS);
        EXPECT_EQ(m_second.statuses[0].channel, CHANNEL);
        EXPECT_EQ(linesWith("INFO"), 2U); // joining, then connected
        EXPECT_EQ(linesWith("192.168.1.42"), 1U);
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
        ASSERT_EQ(m_first.statuses.size(), 2U);
        EXPECT_EQ(m_first.statuses[1].state, WifiState::JOINING);
        m_system.advance(WifiManager::RECONNECT_DELAY * 2);
        EXPECT_EQ(m_driver.joins.size(), 1U);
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
        m_driver.startResult = AbsWifiDriver::StartResult::FAILED;

        EXPECT_FALSE(m_manager.init());

        EXPECT_EQ(m_manager.status().state, WifiState::OFF);
        EXPECT_TRUE(m_driver.joins.empty());
        EXPECT_EQ(linesWith("ERROR"), 1U);
    }

} // namespace
} // namespace quadrille::wifi
