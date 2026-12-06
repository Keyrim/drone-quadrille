#include "diag/services/logger.hpp"

#include "diag/constants/log_constants.hpp"
#include "diag/services/diag_manager.hpp"

#include <act_foundation/logger/logs_level.hpp>

#include <atomic>
#include <cstdint>

namespace quadrille::diag
{

using act::foundation::LogsLevel;

Logger::Logger(DiagManager &manager, Logger *parent, const char *name)
    : m_manager(manager),
      m_parent(parent),
      m_name(name),
      m_level(parent == nullptr ? static_cast<std::int8_t>(MIN_LEVEL) : FOLLOW_PARENT),
      m_next(manager.m_firstLogger)
{
    manager.m_firstLogger = this;
}

Logger::~Logger()
{
    Logger **link = &m_manager.m_firstLogger;
    while (*link != nullptr && *link != this)
    {
        link = &(*link)->m_next;
    }
    if (*link == this)
    {
        *link = m_next;
    }
}

Logger Logger::createSubLogger(const char *name)
{
    return Logger{m_manager, this, name};
}

void Logger::setLevel(LogsLevel::Enum level)
{
    m_level.store(static_cast<std::int8_t>(level), std::memory_order_relaxed);
}

void Logger::followParent()
{
    if (m_parent != nullptr)
    {
        m_level.store(FOLLOW_PARENT, std::memory_order_relaxed);
    }
}

LogsLevel::Enum Logger::level() const
{
    const Logger *logger = this;
    std::int8_t level = logger->m_level.load(std::memory_order_relaxed);
    // The root always has a level of its own, so the walk ends there.
    while (level == FOLLOW_PARENT)
    {
        logger = logger->m_parent;
        level = logger->m_level.load(std::memory_order_relaxed);
    }
    return static_cast<LogsLevel::Enum>(level);
}

bool Logger::isEnabled(LogsLevel::Enum level) const
{
    return level >= this->level();
}

const char *Logger::name() const
{
    return m_name;
}

const Logger *Logger::parent() const
{
    return m_parent;
}

} // namespace quadrille::diag
