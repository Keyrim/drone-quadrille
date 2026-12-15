#pragma once

#include "diag/services/logger.hpp"

#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <optional>
#include <string>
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
 *        every CONFIG_POLL_PERIOD, and taken by its content once it stays the same
 * @note A save in place truncates the file before it writes it: a content is handled (set in the
 *       store, or refused and logged) only when two reads in a row give it, and it differs from
 *       the content handled last.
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
     * @brief Read the file and handle its content at once, then start a thread that calls
     *        pollOnce() every CONFIG_POLL_PERIOD
     * @note A file missing is logged once, as a warning, and sets an empty configuration. A file
     *       that does not parse is logged, and the store keeps its configuration. Does nothing
     *       when started already.
     */
    void start();

    /** @brief Stop the thread, once the read in progress ends, and join it */
    void stop();

    /**
     * @brief Read the file, and handle its content if it is the same as at the read before and
     *        differs from the content handled last
     * @note What the thread calls; a test calls it without the thread. Not from two threads at a
     *       time, nor from the thread while it runs.
     */
    void pollOnce();

  private:
    /** @brief The loop of the thread: calls pollOnce(), then waits a period */
    void run();

    /** @brief Read the file; no value when it is missing or cannot be opened */
    [[nodiscard]] std::optional<std::string> read() const;

    /** @brief Set a content in the store, or log why it is refused */
    void handle(const std::optional<std::string> &content);

  private:
    TelemetryConfigStore &m_store;
    diag::Logger m_logger;
    std::filesystem::path m_path;
    std::optional<std::string> m_previous; ///< The content of the read before; none if missing
    bool m_hasPrevious{false};             ///< There was a read before
    std::optional<std::string> m_handled;  ///< The content handled last; none if missing
    bool m_hasHandled{false};              ///< A content was handled
    std::mutex m_mutex;                    ///< Guards m_stopping
    std::condition_variable m_wakeUp;
    bool m_stopping{false};
    std::thread m_thread;
};

} // namespace quadrille::telemetry
