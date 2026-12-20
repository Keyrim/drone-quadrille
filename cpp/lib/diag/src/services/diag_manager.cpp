#include "diag/services/diag_manager.hpp"

#include "diag/services/abs_log_sink.hpp"
#include "diag/services/logger.hpp"
#include "time/types/clocks.hpp"

#include <atomic>
#include <cstddef>
#include <string_view>

namespace quadrille::diag
{

namespace
{

    /**
     * @brief Test if a logger has a path: its name ends the path, and its parents have the rest,
     *        from the last name to the first
     */
    bool hasPath(const Logger &logger, std::string_view path)
    {
        for (const Logger *named = &logger; named->parent() != nullptr; named = named->parent())
        {
            const std::string_view name{named->name()};
            if (!path.ends_with(name))
            {
                return false;
            }
            path.remove_suffix(name.size());
            if (named->parent()->parent() == nullptr)
            {
                break;
            }
            if (!path.ends_with('.'))
            {
                return false;
            }
            path.remove_suffix(1);
        }
        return path.empty();
    }

} // namespace

DiagManager::DiagManager(time::Clocks clocks, time::TimeManager &time, AbsLogSink &sink)
    : m_clocks(clocks),
      m_time(time),
      m_sink(sink),
      m_root(*this, nullptr, nullptr)
{
}

bool DiagManager::init()
{
    if (m_sink.start() != AbsLogSink::StartResult::OK)
    {
        return false;
    }
    m_started.store(true, std::memory_order_release);
    return true;
}

DiagManager::AddSinkResult DiagManager::addSink(AbsLogSink &sink)
{
    if (!m_started.load(std::memory_order_acquire))
    {
        return AddSinkResult::NOT_STARTED;
    }
    // Only one thread adds: the count is written here alone.
    const std::size_t count = m_addedCount.load(std::memory_order_relaxed);
    if (count == ADDED_SINKS)
    {
        return AddSinkResult::NO_PLACE;
    }
    if (sink.start() != AbsLogSink::StartResult::OK)
    {
        return AddSinkResult::NOT_STARTED;
    }
    m_added[count] = &sink;
    m_addedCount.store(count + 1, std::memory_order_release);
    return AddSinkResult::OK;
}

Logger DiagManager::createLogger(const char *name)
{
    return m_root.createSubLogger(name);
}

Logger &DiagManager::rootLogger()
{
    return m_root;
}

Logger *DiagManager::findLogger(std::string_view path)
{
    Logger *const *link = &m_firstLogger;
    while (*link != nullptr && !hasPath(**link, path))
    {
        link = &(*link)->m_next;
    }
    return *link;
}

} // namespace quadrille::diag
