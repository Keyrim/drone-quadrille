#pragma once

#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <cstdint>

// The time and the diag of the checks of datalink on the Wi-Fi module, one for every check: the
// diag writes to the USB serial port, whose driver installs once.

namespace quadrille::datalink
{

/** @brief Why startCheckManagers() failed */
enum class CheckManagersResult : std::uint8_t
{
    OK,          ///< The time and the diag run
    NOT_STARTED, ///< The time or the diag did not start, at the first call
};

/**
 * @brief Get the display time of the checks, made at the first call, so that a static object of a
 *        check that takes it when it is made finds it made
 * @return The time, started by startCheckManagers()
 */
[[nodiscard]] time::TimeManager &checkTime();

/**
 * @brief Get the diag of the checks, on the USB serial port, made at the first call, so that a
 *        static object of a check that takes it when it is made finds it made
 * @param clocks The clocks of the logs, read at the first call only: every check is given those of
 *               the program
 * @return The diag, started by startCheckManagers()
 */
[[nodiscard]] diag::DiagManager &checkDiag(time::Clocks clocks);

/**
 * @brief Start checkTime(), then checkDiag(), at the first call only; a later call gives what the
 *        first gave
 * @param clocks The clocks of the logs, given to checkDiag()
 * @return OK if both run, else NOT_STARTED
 * @note From one task at a time, as app_main() runs the checks.
 */
[[nodiscard]] CheckManagersResult startCheckManagers(time::Clocks clocks);

} // namespace quadrille::datalink
