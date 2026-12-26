#include "rc/linux/usb_silence_watch.hpp"

#include <act_os/clock.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <optional>

namespace quadrille::rc
{
namespace
{

    using std::chrono::milliseconds;

    /** @brief The time between two transfers of the radio */
    constexpr milliseconds PERIOD{100};
    /** @brief The silence of the spec: pinned here, not read from the constant */
    constexpr milliseconds LIMIT{300};
    constexpr milliseconds ONE_MS{1};
    constexpr milliseconds ONE_SECOND{1000};

    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class UsbSilenceWatchTest : public ::testing::Test
    {
      protected:
        /** @brief Let the time run, then ask, with the count as it is */
        [[nodiscard]] bool isSendingAfter(milliseconds duration)
        {
            m_now += duration;
            return m_watch.isSending(m_transfers, m_now);
        }

        /** @brief Let the time run, then ask, with one transfer more */
        [[nodiscard]] bool isSendingAfterATransfer(milliseconds duration)
        {
            ++m_transfers;
            return isSendingAfter(duration);
        }

        /** @brief Have the radio send, from a count just seen */
        void send()
        {
            static_cast<void>(isSendingAfter(ONE_MS));
            for (unsigned transfer = 1; transfer < UsbSilenceWatch::TRANSFERS_TO_SEND; ++transfer)
            {
                ASSERT_FALSE(isSendingAfterATransfer(PERIOD));
            }
            ASSERT_TRUE(isSendingAfterATransfer(PERIOD));
        }

        UsbSilenceWatch m_watch;
        std::uint32_t m_transfers{984};
        act::os::Clock::time_point m_now{ONE_SECOND};
    };

    TEST_F(UsbSilenceWatchTest, SendsAfterThreeTransfers)
    {
        EXPECT_FALSE(isSendingAfter(ONE_MS));
        EXPECT_FALSE(isSendingAfterATransfer(PERIOD));
        EXPECT_FALSE(isSendingAfterATransfer(PERIOD));
        // Between two transfers, nothing changes.
        EXPECT_FALSE(isSendingAfter(PERIOD / 2));
        EXPECT_TRUE(isSendingAfterATransfer(PERIOD / 2));
        EXPECT_TRUE(isSendingAfter(PERIOD / 2));
    }

    TEST_F(UsbSilenceWatchTest, IsSilentAfterTheLimit)
    {
        send();

        EXPECT_TRUE(isSendingAfter(LIMIT - ONE_MS));
        EXPECT_FALSE(isSendingAfter(ONE_MS));
        // One transfer does not bring back what the sticks were.
        EXPECT_FALSE(isSendingAfterATransfer(ONE_MS));
    }

    TEST_F(UsbSilenceWatchTest, OneTransferAloneIsNothing)
    {
        constexpr unsigned SECONDS{5};
        send();
        ASSERT_FALSE(isSendingAfter(LIMIT));

        for (unsigned second = 0; second < SECONDS; ++second)
        {
            EXPECT_FALSE(isSendingAfterATransfer(ONE_SECOND));
            EXPECT_FALSE(isSendingAfter(PERIOD));
        }
    }

    TEST_F(UsbSilenceWatchTest, ALateBeatIsNoSilence)
    {
        send();

        // The laptop did not run for 500 ms; the radio went on sending.
        m_transfers += 4;
        EXPECT_TRUE(isSendingAfterATransfer(5 * PERIOD));
        EXPECT_TRUE(isSendingAfter(PERIOD));
    }

    TEST_F(UsbSilenceWatchTest, WithNoCountItAlwaysSends)
    {
        EXPECT_TRUE(m_watch.isSending(std::nullopt, m_now));
        EXPECT_TRUE(m_watch.isSending(std::nullopt, m_now + ONE_SECOND));

        send();
        EXPECT_TRUE(m_watch.isSending(std::nullopt, m_now + ONE_SECOND));
    }

    TEST_F(UsbSilenceWatchTest, ARestartForgets)
    {
        send();

        m_watch.restart();

        EXPECT_FALSE(isSendingAfter(ONE_MS));
        send();
    }

} // namespace
} // namespace quadrille::rc
