#pragma once

#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"

namespace quadrille::datalink
{

/**
 * @brief Run the speed test of the UART link on the flight controller board: a node of datalink,
 *        a flight controller, over Usart1Link at SPEED_TEST_BAUD, against the gateway of the Wi-Fi
 *        module (link_speed_test.hpp), its identity and its start number drawn from the RNG of the
 *        STM32; logs its report, then the least stack left free by the task of datalink, the
 *        receive task of the link and the calling task, in words, then its verdict
 * @param time The time of the board, started
 * @param diag The logs of the board, started
 * @return true if nothing was lost and nothing taken twice; false too when the RNG gave no number
 * @note Waits for the gateway for ever. Called once, from a task of a priority below the task of
 *       datalink, so that the test never starves the link. The link and the task of datalink keep
 *       running once it returns: the peer may wait for the acknowledgements of its last records.
 */
bool runUartSpeedTest(time::TimeManager &time, diag::DiagManager &diag);

} // namespace quadrille::datalink
