#pragma once

#include "datalink/models/node_identity.hpp"
#include "datalink/types/node_type.hpp"

#include <freertos/FreeRTOS.h>

#include <cstddef>
#include <cstdint>

// What the checks of a link of the Wi-Fi module share: the task they run in, the object of
// datalink of their node, the identity of their node, the sleep they give it, and their lines. The
// board check runs one check of a link, by the path of the speed test (speed_test_settings.hpp):
// the speed test over the UART, the speed test over UDP, or the relay.

namespace quadrille::datalink
{

/** @brief The longest wait of a check of a link for the nodes at the other end of its path, in
 *         milliseconds: the program of the module must end */
constexpr std::uint32_t LINK_CHECK_PEER_WAIT_MS = 60'000;

/** @brief The priority of the object of datalink of a check of a link, as in the program of the
 *         gateway */
constexpr UBaseType_t LINK_CHECK_DATALINK_PRIORITY = configMAX_PRIORITIES - 5U;

/** @brief The size of the stack of the object of datalink of a check of a link, in bytes, as in
 *         the program of the gateway */
constexpr std::size_t LINK_CHECK_DATALINK_STACK_BYTES = 3584;

/** @brief Why runLinkCheckTask() failed */
enum class LinkCheckTaskResult : std::uint8_t
{
    OK,        ///< The job ended
    NOT_ENDED, ///< The job did not end in time
};

/**
 * @brief Run a job in the task of the checks of a link, and wait for its end, as long as a check
 *        of a link takes at the most: the wait for its peers, LINK_CHECK_PEER_WAIT_MS, its run,
 *        LinkSpeedTest::RUN_BOUND_MS, and its report
 * @param check The name of the check, at the start of the line printed when the job does not end,
 *              and the name of the task
 * @param job Run once, in the task
 * @param stackLeftBytes Where the least stack the task left free is written, in bytes, once the
 *                       job ended
 * @return OK once the job ended; NOT_ENDED when it did not in time, printed
 * @note The task has the priority below the object of datalink, so that the job never starves the
 *       link, and a stack of 4096 bytes, for the speed test, which encodes a record and a frame on
 *       it. Called once, from app_main(): the task and its stack are static, and the task suspends
 *       itself once the job ended.
 */
[[nodiscard]] LinkCheckTaskResult runLinkCheckTask(const char *check,
                                                   void (*job)(),
                                                   std::uint32_t &stackLeftBytes);

/**
 * @brief Block the calling task for the time asked, and for one tick at least, so that the tasks
 *        below it run: at 100 Hz, a time under 10 ms is 0 ticks. The sleep a check gives the node
 *        it runs
 * @param milliseconds The time to sleep
 */
void sleepInLinkCheck(std::uint32_t milliseconds);

/**
 * @brief Read the least stack the calling task left free, in bytes: what the StackProbe of the
 *        node of a check reads, in its object of datalink
 * @return The bytes never used
 */
[[nodiscard]] std::uint32_t linkCheckStackLeftBytes();

/**
 * @brief Draw the identity of the node of a check, two words of esp_random(), and its start
 *        number, one
 * @param type The type of the node
 * @return The identity, the type and the start number of the node
 */
[[nodiscard]] NodeIdentity drawLinkCheckIdentity(NodeType type);

/**
 * @brief Print a number a check of a link measured, with nothing expected
 * @param check The name of the check, at the start of the line
 * @param name The name of the number
 * @param value The number
 */
void printLinkCheckValue(const char *check, const char *name, std::uint32_t value);

} // namespace quadrille::datalink
