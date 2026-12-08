#pragma once

namespace quadrille::datalink
{

/**
 * @brief Check datalink on the Wi-Fi module: three managers, drone - gateway - ground, over
 *        links in memory, each in its own EspDatalinkDriver, under a time and a diag of their
 *        own, on the real chip (board_scenario.hpp); prints each result next to the value expected
 * @return true if every result is the one expected
 * @note Blocks for about 10 s; called once, from app_main(): the scenario it runs keeps its nodes
 *       in static memory, and runs once only.
 */
bool runBoardCheck();

} // namespace quadrille::datalink
