#pragma once

#include <act_foundation/logger/logs_level.hpp>

#include <cstddef>

namespace quadrille::diag
{

/** @brief The size of a line of log, its end of line included, in bytes; a longer one is cut */
constexpr std::size_t LINE_SIZE = 160;

/** @brief The count of decimals of a float written in a log */
constexpr int FLOAT_DECIMALS = 3;

/**
 * @brief The minimum level of the logs compiled: a log below it is not built, neither its call
 *        nor its text
 * @note Set by QUADRILLE_LOG_MIN_LEVEL, in cpp/config/default.cmake.
 */
constexpr act::foundation::LogsLevel::Enum MIN_LEVEL =
    static_cast<act::foundation::LogsLevel::Enum>(QUADRILLE_LOG_MIN_LEVEL);

static_assert(MIN_LEVEL >= act::foundation::LogsLevel::TRACE &&
                  MIN_LEVEL <= act::foundation::LogsLevel::NONE,
              "QUADRILLE_LOG_MIN_LEVEL is not a level");

} // namespace quadrille::diag
