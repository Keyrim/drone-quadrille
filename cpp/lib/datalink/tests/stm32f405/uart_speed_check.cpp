// The speed test on the flight controller board: LinkSpeedTest over Usart1Link, with its
// FreeRtosDatalinkDriver, against the other end of the path of speed_test_settings.hpp, the gateway
// of the Wi-Fi module on UART, the ground behind it on CHAIN, its identity and its start number
// drawn from the RNG of the STM32.

#include "uart_speed_check.hpp"

#include "link_speed_test.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/stm32f405/freertos_datalink_driver.hpp"
#include "datalink/stm32f405/usart1_link.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "time/services/time_manager.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <portmacro.h>
#include <projdefs.h>
#include <stm32f4xx.h>
#include <stm32f4xx_ll_bus.h>
#include <stm32f4xx_ll_rng.h>
#include <task.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>

namespace quadrille::datalink
{
namespace
{

    /** @brief The reads of the status of the RNG for one word, at the most: a word takes 40
     *         periods of its clock of 48 MHz, under 1 us, and a read a few cycles at 168 MHz */
    constexpr std::uint32_t RNG_POLLS = 10'000;

    /** @brief The tries of the RNG for one word, each after a restart but the first */
    constexpr std::uint32_t RNG_TRIES = 3;

    /** @brief The pause after each line logged, in milliseconds: RTT drops a line it cannot hold */
    constexpr std::uint32_t LINE_PAUSE_MS = 10;

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the objects of the test,
    // static, never destroyed: the peer may wait for the acknowledgements of its last records once
    // the test is over. The link and the driver are made before the scheduler starts.
    Usart1Link link{SPEED_TEST_BAUD};
    FreeRtosDatalinkDriver driver;
    /** @brief Made by runUartSpeedTest(), once the identity is drawn; a UART never runs a window
     *         larger than the default, so it holds no more */
    std::optional<BasicLinkSpeedTest<MAX_IN_FLIGHT_PER_NEIGHBOUR>> speedTest;
    // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

    /** @brief Why drawWord() or drawIdentity() failed */
    enum class DrawResult : std::uint8_t
    {
        OK,      ///< The words are drawn
        NO_WORD, ///< The RNG gave no word in RNG_TRIES tries: a seed or a clock error, or no word
    };

    // The address of the peripheral, from CMSIS.
    // NOLINTBEGIN(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief The RNG of the STM32 */
    RNG_TypeDef *rng()
    {
        return RNG;
    }

    // NOLINTEND(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)

    /** @brief Tell whether the RNG is in a seed or a clock error */
    bool rngInError()
    {
        return LL_RNG_IsActiveFlag_SECS(rng()) != 0U || LL_RNG_IsActiveFlag_CECS(rng()) != 0U;
    }

    /** @brief Restart the RNG after an error: its flags cleared, then RNGEN cleared and set
     *         (RM0090, 24.3.3) */
    void restartRng()
    {
        LL_RNG_ClearFlag_SEIS(rng());
        LL_RNG_ClearFlag_CEIS(rng());
        LL_RNG_Disable(rng());
        LL_RNG_Enable(rng());
    }

    /**
     * @brief Draw a word from the RNG, started: read once DRDY is set, dropped when a seed or a
     *        clock error came with it, as a word of a seed error may lack entropy (RM0090, 24.3.3)
     * @param word Where the word is written
     * @return OK, or NO_WORD after RNG_TRIES tries, each restarting the RNG after an error or a
     *         wait of RNG_POLLS reads
     */
    [[nodiscard]] DrawResult drawWord(std::uint32_t &word)
    {
        for (std::uint32_t tryCount = 0; tryCount < RNG_TRIES; ++tryCount)
        {
            for (std::uint32_t poll = 0; poll < RNG_POLLS && !rngInError(); ++poll)
            {
                if (LL_RNG_IsActiveFlag_DRDY(rng()) != 0U)
                {
                    word = LL_RNG_ReadRandData32(rng());
                    if (!rngInError())
                    {
                        return DrawResult::OK;
                    }
                    break;
                }
            }
            restartRng();
        }
        return DrawResult::NO_WORD;
    }

    /**
     * @brief Draw the identity of the node, two words, and its start number, one, from the RNG,
     *        clocked by the 48 MHz of the PLL; the RNG is stopped again once they are drawn
     * @param identity Where the identity and the start number are written
     * @return OK, or NO_WORD when the RNG gave no word
     */
    [[nodiscard]] DrawResult drawIdentity(NodeIdentity &identity)
    {
        LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_RNG);
        LL_RNG_Enable(rng());
        std::uint32_t high = 0;
        std::uint32_t low = 0;
        std::uint32_t start = 0;
        const bool drawn = drawWord(high) == DrawResult::OK && drawWord(low) == DrawResult::OK &&
                           drawWord(start) == DrawResult::OK;
        LL_RNG_Disable(rng());
        LL_AHB2_GRP1_DisableClock(LL_AHB2_GRP1_PERIPH_RNG);
        if (!drawn)
        {
            return DrawResult::NO_WORD;
        }
        identity.id = (NodeId{high} << std::numeric_limits<std::uint32_t>::digits) | low;
        identity.start = start;
        return DrawResult::OK;
    }

    /** @brief Blocks the calling task for the time asked, and for one tick at least, so that the
     *         tasks below it run */
    void sleepMs(std::uint32_t milliseconds)
    {
        vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(milliseconds)));
    }

    /** @brief Log a number of the test, then pause LINE_PAUSE_MS */
    void logValue(const diag::Logger &logger, const char *name, std::uint32_t value)
    {
        logger.info() << "speed test: " << name << ' ' << value;
        sleepMs(LINE_PAUSE_MS);
    }

} // namespace

bool runUartSpeedTest(time::TimeManager &time, diag::DiagManager &diag)
{
    const diag::Logger &logger = diag.rootLogger();
    const std::optional<NodeType> peer =
        speedTestPeer(NodeType::FLIGHT_CONTROLLER, SPEED_TEST_PATH);
    if (!peer.has_value())
    {
        logger.info() << "speed test: the flight controller board is not on the path "
                      << speedTestPathName(SPEED_TEST_PATH) << ", nothing to test: skipped";
        sleepMs(LINE_PAUSE_MS);
        return true;
    }
    NodeIdentity self{.id = 0, .type = NodeType::FLIGHT_CONTROLLER, .start = 0};
    if (drawIdentity(self) != DrawResult::OK)
    {
        logger.error() << "speed test: the RNG gave no number";
        return false;
    }
    const LinkSpeedTestOptions options{
        .self = self,
        .peer = *peer,
        .sends = speedTestSends(NodeType::FLIGHT_CONTROLLER),
        .peerSends = speedTestSends(*peer),
        .path = SPEED_TEST_PATH,
        .timing = UART_TIMING,
        // The UART of the board is on the path, its narrowest hop.
        .baud = SPEED_TEST_BAUD,
        .peerWaitMs = 0, // for ever: the peer may start long after the board
        .window = MAX_IN_FLIGHT_PER_NEIGHBOUR,
        .datagramSize = 0, // a UART
    };
    const LinkSpeedTestResult result =
        speedTest.emplace(time, diag, driver, link, options).run(&sleepMs);

    logValue(logger, "datalinkStackLeftWords", driver.minimumFreeStackWords());
    logValue(logger, "receiveStackLeftWords", link.minimumFreeStackWords());
    logValue(logger,
             "testStackLeftWords",
             static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr)));
    logger.info() << "speed test: " << (result.passed ? "ok" : "FAILED");
    sleepMs(LINE_PAUSE_MS);
    return result.passed;
}

} // namespace quadrille::datalink
