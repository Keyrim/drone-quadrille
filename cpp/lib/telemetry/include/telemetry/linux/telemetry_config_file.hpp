#pragma once

#include "diag/services/logger.hpp"

#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <thread>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

class TelemetryConfigStore;

/**
 * @brief The YAML file of the configuration, one client of the store: read at start, then again
 *        whenever its time of modification changes
 */
class TelemetryConfigFile
{
  public:
    /**
     * @brief Constructor; nothing is read
     * @param diag The logs, which gives the logger `telemetry`; must outlive the file
     * @param store Where the configuration is set; must outlive the file
     * @param path The YAML file
     */
    TelemetryConfigFile(diag::DiagManager &diag,
                        TelemetryConfigStore &store,
                        std::filesystem::path path);

    /** @brief Stop the thread */
    ~TelemetryConfigFile();

    TelemetryConfigFile(const TelemetryConfigFile &) = delete;
    TelemetryConfigFile(TelemetryConfigFile &&) = delete;
    TelemetryConfigFile &operator=(const TelemetryConfigFile &) = delete;
    TelemetryConfigFile &operator=(TelemetryConfigFile &&) = delete;

  public:
    /**
     * @brief Read the file and set it in the store, then start a thread that reads it again
     *        whenever its time of modification changes, polled every CONFIG_POLL_PERIOD
     * @note A file missing is logged once, as a warning, and sets an empty configuration. A file
     *       that does not parse is logged, and the store keeps its configuration. Does nothing
     *       when started already.
     */
    void start();

    /** @brief Stop the thread, once the read in progress ends, and join it */
    void stop();

  private:
    /** @brief The loop of the thread: reads the file again when it changed, then waits a period */
    void run();

    /** @brief Read the file if it changed since the last read, and set it in the store */
    void poll();

  private:
    TelemetryConfigStore &m_store;
    diag::Logger m_logger;
    std::filesystem::path m_path;
    std::filesystem::file_time_type m_seen{}; ///< The time of modification last read
    bool m_missing{false};                    ///< The file was missing at the last poll
    std::mutex m_mutex;                       ///< Guards m_stopping
    std::condition_variable m_wakeUp;
    bool m_stopping{false};
    std::thread m_thread;
};

} // namespace quadrille::telemetry
