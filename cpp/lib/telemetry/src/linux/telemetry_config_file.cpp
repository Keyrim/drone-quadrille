#include "telemetry/linux/telemetry_config_file.hpp"

#include "diag/services/diag_manager.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_yaml.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <mutex>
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
    poll();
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

void TelemetryConfigFile::run()
{
    std::unique_lock lock{m_mutex};
    // The period is real time of the laptop, not the clocks of the program.
    while (!m_wakeUp.wait_for(lock, CONFIG_POLL_PERIOD, [this] { return m_stopping; }))
    {
        lock.unlock();
        poll();
        lock.lock();
    }
}

void TelemetryConfigFile::poll()
{
    std::error_code error;
    const std::filesystem::file_time_type modified =
        std::filesystem::last_write_time(m_path, error);
    if (error)
    {
        if (!m_missing)
        {
            m_missing = true;
            m_logger.warning() << "the configuration file " << m_path.string()
                               << " is missing: every group is off";
            m_seen = {};
            // An empty configuration is always valid: the store takes it.
            [[maybe_unused]] const auto result = m_store.set({});
        }
        return;
    }
    if (!m_missing && modified == m_seen)
    {
        return;
    }
    m_missing = false;
    m_seen = modified;

    std::string text;
    // The stream throws only if asked to: a failed read leaves the text short, and the parse
    // says so.
    {
        const std::ifstream file{m_path, std::ios::binary};
        if (!file)
        {
            m_logger.error() << "the configuration file " << m_path.string()
                             << " cannot be opened, the configuration is kept";
            return;
        }
        text.assign(std::istreambuf_iterator<char>{file.rdbuf()}, std::istreambuf_iterator<char>{});
    }

    GroundConfig config;
    std::string why;
    if (parseTelemetryYaml(text, config, why) != YamlResult::OK)
    {
        m_logger.error() << "the configuration file " << m_path.string() << " is refused, "
                         << "the configuration is kept: " << why;
        return;
    }
    [[maybe_unused]] const auto result = m_store.set(std::move(config));
}

} // namespace quadrille::telemetry
