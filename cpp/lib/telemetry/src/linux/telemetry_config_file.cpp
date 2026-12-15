#include "telemetry/linux/telemetry_config_file.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_yaml.hpp"

#include <filesystem>
#include <fstream>
#include <ios>
#include <iterator>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

namespace quadrille::telemetry
{

TelemetryConfigFile::TelemetryConfigFile(diag::DiagManager &diag,
                                         TelemetryConfigStore &store,
                                         std::filesystem::path path)
    : m_store(store),
      m_logger(diag.createLogger("telemetry")),
      m_path(std::move(path))
{
}

TelemetryConfigFile::~TelemetryConfigFile()
{
    stop();
}

void TelemetryConfigFile::start()
{
    if (m_thread.joinable())
    {
        return;
    }
    {
        const std::scoped_lock guard{m_mutex};
        m_stopping = false;
    }
    const std::optional<std::string> content = read();
    handle(content);
    m_previous = content;
    m_hasPrevious = true;
    // std::thread throws when the OS cannot make a thread (CPP-5): logged, the file is read once.
    try
    {
        m_thread = std::thread{[this] { run(); }};
    }
    catch (const std::system_error &error)
    {
        m_logger.error() << "the file " << m_path.string()
                         << " is read once, no thread to watch it: " << error.what();
    }
}

void TelemetryConfigFile::stop()
{
    if (!m_thread.joinable())
    {
        return;
    }
    {
        const std::scoped_lock guard{m_mutex};
        m_stopping = true;
    }
    m_wakeUp.notify_one();
    m_thread.join();
}

void TelemetryConfigFile::pollOnce()
{
    const std::optional<std::string> content = read();
    const bool stable = m_hasPrevious && content == m_previous;
    m_previous = content;
    m_hasPrevious = true;
    if (stable && (!m_hasHandled || content != m_handled))
    {
        handle(content);
    }
}

void TelemetryConfigFile::run()
{
    std::unique_lock lock{m_mutex};
    // The period is real time of the laptop, not the clocks of the program.
    while (!m_wakeUp.wait_for(lock, CONFIG_POLL_PERIOD, [this] { return m_stopping; }))
    {
        lock.unlock();
        pollOnce();
        lock.lock();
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

void TelemetryConfigFile::handle(const std::optional<std::string> &content)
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
