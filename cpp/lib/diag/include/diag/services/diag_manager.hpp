#pragma once

#include "diag/services/logger.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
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
    /** @brief Why addSink() failed */
    enum class AddSinkResult : std::uint8_t
    {
        OK,          ///< The sink is added: it gets each line written from now on
        NO_PLACE,    ///< ADDED_SINKS sinks are added already
        NOT_STARTED, ///< The manager is not started, or the sink did not start
    };

    /** @brief How many sinks addSink() adds, beside the one given to the constructor */
    static constexpr std::size_t ADDED_SINKS = 2;

  public:
    /**
     * @brief Constructor
     * @param clocks The clocks, both read by each log; each must outlive the manager
     * @param time The display time of the node; must outlive the manager
     * @param sink Where the logs are written; must outlive the manager
     */
    DiagManager(time::Clocks clocks, time::TimeManager &time, AbsLogSink &sink);

    /** @brief Nothing special: the loggers are destroyed before their manager */
    ~DiagManager() override = default;

  public:
    /**
     * @brief Start the sink; no log is written before
     * @return true if the sink started, false otherwise
     */
    bool init() override;

    /**
     * @brief Start a sink, then write each later line to it too, beside the first sink
     * @note At start-up, from one thread at a time, once init() succeeded; the other threads may
     *       log meanwhile: a line is written to the sink or not, never half of it. A sink added
     *       is never removed, and must outlive the manager.
     * @param sink The sink to add
     * @return OK if it is added, else why not
     */
    [[nodiscard]] AddSinkResult addSink(AbsLogSink &sink);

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

    time::Clocks m_clocks;
    time::TimeManager &m_time;
    AbsLogSink &m_sink;
    std::atomic<bool> m_started{false};
    /** @brief The sinks added; the first m_addedCount are in place */
    std::array<AbsLogSink *, ADDED_SINKS> m_added{};
    /** @brief How many sinks of m_added are in place; published after the sink is stored */
    std::atomic<std::size_t> m_addedCount{0};
    /** @brief The head of the list of every logger; before m_root, which links itself in */
    Logger *m_firstLogger{nullptr};
    Logger m_root;
};

} // namespace quadrille::diag
