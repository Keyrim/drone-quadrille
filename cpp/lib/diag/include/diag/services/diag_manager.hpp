#pragma once

#include "diag/services/logger.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <atomic>
#include <string_view>

namespace quadrille::time
{
class TimeManager;
} // namespace quadrille::time

namespace quadrille::diag
{

class AbsLogSink;

/**
 * @brief The logs of the system (docs/architecture/components/diag.md): the tree of the loggers,
 *        which it keeps, and the sink their logs are written to
 */
class DiagManager : public act::foundation::AbsManager
{
  public:
    /**
     * @brief Constructor
     * @param time The time, read by each log; must outlive the manager
     * @param sink Where the logs are written; must outlive the manager
     */
    DiagManager(const time::TimeManager &time, AbsLogSink &sink);

    /** @brief Nothing special: the loggers are destroyed before their manager */
    ~DiagManager() override = default;

  public:
    /**
     * @brief Start the sink; no log is written before
     * @return true if the sink started, false otherwise
     */
    bool init() override;

    /**
     * @brief Make a logger under the root: the logger of a component
     * @param name The name of the logger, a string literal: kept, not copied
     * @return The logger, which follows the level of the root
     */
    [[nodiscard]] Logger createLogger(const char *name);

    /**
     * @brief Get the root of the tree: it has no name, and starts at MIN_LEVEL
     * @return The root logger
     */
    [[nodiscard]] Logger &rootLogger();

    /**
     * @brief Find a logger by its path
     * @param path The names from the root, joined by '.': `baro.i2c`; empty for the root
     * @return The logger; nullptr if none has this path
     */
    [[nodiscard]] Logger *findLogger(std::string_view path);

  private:
    friend class Logger;
    friend class LogStream;

    const time::TimeManager &m_time;
    AbsLogSink &m_sink;
    std::atomic<bool> m_started{false};
    /** @brief The head of the list of every logger; before m_root, which links itself in */
    Logger *m_firstLogger{nullptr};
    Logger m_root;
};

} // namespace quadrille::diag
