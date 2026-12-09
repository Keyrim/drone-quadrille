#pragma once

#include "diag/services/diag_manager.hpp"
#include "time/services/time_manager.hpp"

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
 * @brief Get the time of the checks, made at the first call, so that a static object of a check
 *        that takes it when it is made finds it made
 * @return The time, started by startCheckManagers()
 */
[[nodiscard]] time::TimeManager &checkTime();

/**
 * @brief Get the diag of the checks, on the USB serial port, made at the first call, so that a
 *        static object of a check that takes it when it is made finds it made
 * @return The diag, started by startCheckManagers()
 */
[[nodiscard]] diag::DiagManager &checkDiag();

/**
 * @brief Start checkTime(), then checkDiag(), at the first call only; a later call gives what the
 *        first gave
 * @return OK if both run, else NOT_STARTED
 * @note From one task at a time, as app_main() runs the checks.
 */
[[nodiscard]] CheckManagersResult startCheckManagers();

} // namespace quadrille::datalink
