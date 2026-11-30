#pragma once

namespace quadrille::time
{

/**
 * @brief Check the time on the Wi-Fi module: the driver of esp_timer under the time manager, on
 *        the real chip; prints each result next to the value expected
 * @return true if every result is the one expected
 * @note Blocks for about 2 s; called once, from app_main().
 */
bool runBoardCheck();

} // namespace quadrille::time
