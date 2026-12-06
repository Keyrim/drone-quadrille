#pragma once

#include "diag/constants/log_constants.hpp"
#include "diag/services/log_stream.hpp"
#include "diag/services/null_log_stream.hpp"

#include <act_foundation/logger/logs_level.hpp>

#include <atomic>
#include <cstdint>

namespace quadrille::diag
{

class DiagManager;

/**
 * @brief A node of the tree of the loggers, named; a component has its logger, made by
 *        DiagManager::createLogger(), and each of its services a sub-logger of it
 * @note A member of its owner, made at start-up, in one thread: neither copied nor moved, since
 *       the manager keeps its address. Its level is its own once set, else the one of its parent,
 *       read at the time of each log.
 */
class Logger
{
  public:
    /** @brief Forget the logger: the manager finds it no more */
    ~Logger();

    Logger(const Logger &) = delete;
    Logger(Logger &&) = delete;
    Logger &operator=(const Logger &) = delete;
    Logger &operator=(Logger &&) = delete;

  public:
    /**
     * @brief Make a logger under this one
     * @param name The name of the logger, a string literal: kept, not copied
     * @return The logger, which follows the level of this one
     */
    [[nodiscard]] Logger createSubLogger(const char *name);

    /**
     * @brief Start a log at a level
     * @return The stream of the log, or a stream that does nothing when TLevel is below the
     *         minimum compiled
     */
    template <act::foundation::LogsLevel::Enum TLevel>
    [[nodiscard, gnu::always_inline]] auto log() const
    {
        if constexpr (TLevel >= MIN_LEVEL)
        {
            return LogStream{*this, TLevel};
        }
        else
        {
            return NullLogStream{};
        }
    }

    /** @brief Start a log at TRACE; @return The stream of the log */
    [[nodiscard, gnu::always_inline]] auto trace() const
    {
        return log<act::foundation::LogsLevel::TRACE>();
    }

    /** @brief Start a log at DEBUG; @return The stream of the log */
    [[nodiscard, gnu::always_inline]] auto debug() const
    {
        return log<act::foundation::LogsLevel::DEBG>();
    }

    /** @brief Start a log at INFO; @return The stream of the log */
    [[nodiscard, gnu::always_inline]] auto info() const
    {
        return log<act::foundation::LogsLevel::INFO>();
    }

    /** @brief Start a log at WARNING; @return The stream of the log */
    [[nodiscard, gnu::always_inline]] auto warning() const
    {
        return log<act::foundation::LogsLevel::WARNING>();
    }

    /** @brief Start a log at ERROR; @return The stream of the log */
    [[nodiscard, gnu::always_inline]] auto error() const
    {
        return log<act::foundation::LogsLevel::ERR>();
    }

    /** @brief Start a log at FATAL; @return The stream of the log */
    [[nodiscard, gnu::always_inline]] auto fatal() const
    {
        return log<act::foundation::LogsLevel::FATAL>();
    }

    /**
     * @brief Give the logger a level of its own, in place of the one of its parent
     * @note Callable from any thread, while others log.
     * @param level The lowest level written; NONE writes nothing
     */
    void setLevel(act::foundation::LogsLevel::Enum level);

    /** @brief Follow the level of the parent again; the root keeps its level */
    void followParent();

    /**
     * @brief Get the level in force
     * @return The own level, else the one of the nearest parent that has one
     */
    [[nodiscard]] act::foundation::LogsLevel::Enum level() const;

    /**
     * @brief Test if a log at a level is written
     * @param level The level of the log
     * @return True if level is at or above the level in force
     */
    [[nodiscard]] bool isEnabled(act::foundation::LogsLevel::Enum level) const;

    /**
     * @brief Get the name of the logger
     * @return The name; nullptr for the root
     */
    [[nodiscard]] const char *name() const;

    /**
     * @brief Get the parent of the logger
     * @return The parent; nullptr for the root
     */
    [[nodiscard]] const Logger *parent() const;

  private:
    friend class DiagManager;
    friend class LogStream;

    /** @brief The value of m_level when the logger follows its parent */
    static constexpr std::int8_t FOLLOW_PARENT = -1;

    /**
     * @brief Constructor: link the logger in the list of the manager
     * @param manager The manager of the logger; must outlive it
     * @param parent The parent; nullptr for the root
     * @param name The name, a string literal; nullptr for the root
     */
    Logger(DiagManager &manager, Logger *parent, const char *name);

  private:
    DiagManager &m_manager;
    Logger *m_parent;
    const char *m_name;
    std::atomic<std::int8_t> m_level;
    Logger *m_next{nullptr};
};

} // namespace quadrille::diag
