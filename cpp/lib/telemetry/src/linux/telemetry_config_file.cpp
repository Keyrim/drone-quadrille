#include "telemetry/linux/telemetry_config_file.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/linux/config_file_event.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_yaml.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_os/assert.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <filesystem>
#include <fstream>
#include <ios>
#include <iterator>
#include <optional>
#include <string>
#include <utility>
#include <variant>

namespace quadrille::telemetry
{

TelemetryConfigFile::TelemetryConfigFile(time::Clocks clocks,
                                         diag::DiagManager &diag,
                                         act::ao::AbsActiveObject<ConfigFileEvent> &events,
                                         TelemetryConfigStore &store,
                                         std::filesystem::path path)
    : m_events(events),
      m_store(store),
      m_logger(diag.createLogger("telemetry")),
      m_path(std::move(path)),
      m_poll(clocks.system, [this](act::timer::Timer::StartId start) { postPollDue(start); })
{
}

void TelemetryConfigFile::start()
{
    if (m_started)
    {
        return;
    }
    m_started = true;
    const std::optional<std::string> content = read();
    handleContent(content);
    m_previous = content;
    m_hasPrevious = true;
    // Out of the assertion, whose condition a build without assertions does not evaluate.
    [[maybe_unused]] const bool isAccepted = m_events.postEvent(ConfigFileStart{});
    ACT_OS_ASSERT(isAccepted && "the queue of the file holds a start");
}

void TelemetryConfigFile::stop()
{
    m_started = false;
    m_poll.stop();
}

void TelemetryConfigFile::handle(const ConfigFileEvent &event)
{
    std::visit([this](const auto &message) { take(message); }, event);
}

void TelemetryConfigFile::postPollDue(act::timer::Timer::StartId start)
{
    // A wake-up: one at most waits, and its poll reads the file when it runs.
    if (m_pollDueWaits.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (!m_events.postEvent(ConfigPollDue{start}))
    {
        // Refused, and counted by the object: the next poll due is posted.
        m_pollDueWaits.exchange(false, std::memory_order_acq_rel);
    }
}

void TelemetryConfigFile::take(const ConfigFileStart & /*start*/)
{
    m_poll.startPeriodic(CONFIG_POLL_PERIOD);
}

void TelemetryConfigFile::take(const ConfigPollDue &pollDue)
{
    // Cleared first: a poll due from now on is posted.
    m_pollDueWaits.exchange(false, std::memory_order_acq_rel);
    // A call that a pass of the timers had taken when the timer was stopped or started again.
    if (m_poll.isCurrent(pollDue.start))
    {
        pollOnce();
    }
}

void TelemetryConfigFile::pollOnce()
{
    const std::optional<std::string> content = read();
    const bool stable = m_hasPrevious && content == m_previous;
    m_previous = content;
    m_hasPrevious = true;
    if (stable && (!m_hasHandled || content != m_handled))
    {
        handleContent(content);
    }
}

std::optional<std::string> TelemetryConfigFile::read() const
{
    // The stream throws only if asked to: a failed read leaves the text short, and the parse
    // says so.
    const std::ifstream file{m_path, std::ios::binary};
    if (!file)
    {
        return std::nullopt;
    }
    return std::string{std::istreambuf_iterator<char>{file.rdbuf()},
                       std::istreambuf_iterator<char>{}};
}

void TelemetryConfigFile::handleContent(const std::optional<std::string> &content)
{
    m_handled = content;
    m_hasHandled = true;
    if (!content.has_value())
    {
        m_logger.warning() << "the configuration file " << m_path.string()
                           << " is missing: every group is off";
        // An empty configuration is always valid: the store takes it.
        [[maybe_unused]] const auto result = m_store.set({});
        return;
    }
    GroundConfig config;
    std::string why;
    if (parseTelemetryYaml(*content, config, why) != YamlResult::OK)
    {
        m_logger.error() << "the configuration file " << m_path.string() << " is refused, "
                         << "the configuration is kept: " << why;
        return;
    }
    [[maybe_unused]] const auto result = m_store.set(std::move(config));
}

} // namespace quadrille::telemetry
