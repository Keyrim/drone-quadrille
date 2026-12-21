#pragma once

#include "diag/services/logger.hpp"
#include "telemetry/linux/config_file_event.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_timer/timer.hpp>

#include <atomic>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <variant>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::telemetry
{

/**
 * @brief The YAML file of the configuration, one client of the store: read at start, then again
 *        every CONFIG_POLL_PERIOD, and taken by its content once it stays the same
 * @note A save in place truncates the file before it writes it: a content is handled (set in the
 *       store, or refused and logged) only when two reads in a row give it, and it differs from
 *       the content handled last. The handler of an active object it is given: a periodic timer
 *       of the system clock posts a poll every CONFIG_POLL_PERIOD, which the thread of the object
 *       runs.
 */
class TelemetryConfigFile final : public act::ao::AbsActiveObjectHandler<ConfigFileEvent>
{
  public:
    /** @brief The events the object of the file holds: twice the kinds, as the objects of the
     *         drone. The poll due is a wake-up, kept at one by a flag, and the start comes once
     *         per start(); a program declares its object with it */
    static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<ConfigFileEvent>;

    // One event of each kind may wait, plus the one handled.
    static_assert(QUEUE_CAPACITY >= std::variant_size_v<ConfigFileEvent> + 1);

  public:
    /**
     * @brief Constructor; nothing is read
     * @param clocks The timer managers: the system clock times the polls; must outlive the file
     * @param diag The logs, which gives the logger `telemetry`; must outlive the file
     * @param events The active object whose handler is the file, of QUEUE_CAPACITY, started by
     *        the program once start() returned; must outlive the file
     * @param store Where the configuration is set; must outlive the file
     * @param path The YAML file
     */
    TelemetryConfigFile(time::Clocks clocks,
                        diag::DiagManager &diag,
                        act::ao::AbsActiveObject<ConfigFileEvent> &events,
                        TelemetryConfigStore &store,
                        std::filesystem::path path);

    /** @brief Nothing special: the timer waits for its call in progress */
    ~TelemetryConfigFile() = default;

    TelemetryConfigFile(const TelemetryConfigFile &) = delete;
    TelemetryConfigFile(TelemetryConfigFile &&) = delete;
    TelemetryConfigFile &operator=(const TelemetryConfigFile &) = delete;
    TelemetryConfigFile &operator=(TelemetryConfigFile &&) = delete;

  public:
    /**
     * @brief Read the file and handle its content at once, then post the start, so that the
     *        object calls pollOnce() every CONFIG_POLL_PERIOD
     * @note A file missing is logged once, as a warning, and sets an empty configuration. A file
     *       that does not parse is logged, and the store keeps its configuration. Called once,
     *       before its object starts; does nothing when started already. Never called from the
     *       thread of the object.
     */
    void start();

    /**
     * @brief Stop the timer of the polls
     * @note The program then stops the object: a poll already posted is dropped, the timer being
     *       stopped, and the file is read no more.
     */
    void stop();

    /**
     * @brief Read the file, and handle its content if it is the same as at the read before and
     *        differs from the content handled last
     * @note What the object calls; a test calls it without the object. Not from two threads at a
     *       time, nor while the object runs.
     */
    void pollOnce();

    /**
     * @brief Handle an event, in the thread of the object
     * @note A poll due of a timer stopped or started again since is dropped.
     * @param event The event
     */
    void handle(const ConfigFileEvent &event) override;

    /**
     * @brief Nothing: the start event, posted before the object starts, starts the timer
     * @note Defined here, through the one of the base, so that each file that includes this
     *       header instantiates the base's: a virtual function of a template left uninstantiated
     *       differs between compilers (portability-template-virtual-member-function), as in
     *       datalink.
     */
    void onStart() override
    {
        act::ao::AbsActiveObjectHandler<ConfigFileEvent>::onStart();
    }

  private:
    /**
     * @brief From the call of the timer: post the poll due unless one waits
     * @note A wake-up: a refusal is counted by the object, and clears the flag, so that the next
     *       poll due is posted.
     * @param start The number of the start of the call
     */
    void postPollDue(act::timer::Timer::StartId start);

    /** @brief Start the periodic timer of the polls @param start The start, posted by start() */
    void take(const ConfigFileStart &start);

    /**
     * @brief Poll the file, unless the timer was stopped or started again since
     * @param pollDue The call of the timer, with the number of its start
     */
    void take(const ConfigPollDue &pollDue);

    /** @brief Read the file; no value when it is missing or cannot be opened */
    [[nodiscard]] std::optional<std::string> read() const;

    /** @brief Set a content in the store, or log why it is refused */
    void handleContent(const std::optional<std::string> &content);

  private:
    act::ao::AbsActiveObject<ConfigFileEvent> &m_events;
    TelemetryConfigStore &m_store;
    diag::Logger m_logger;
    std::filesystem::path m_path;
    std::optional<std::string> m_previous; ///< The content of the read before; none if missing
    bool m_hasPrevious{false};             ///< There was a read before
    std::optional<std::string> m_handled;  ///< The content handled last; none if missing
    bool m_hasHandled{false};              ///< A content was handled
    bool m_started{false};                 ///< Started, and not stopped since; of the caller
    /** @brief Whether a poll due waits in the queue: set by the call of the timer, cleared when it
     *         is handled or refused */
    std::atomic<bool> m_pollDueWaits{false};
    // The timer last: destroyed first, waiting for its call in progress, before what the call
    // uses.
    act::timer::Timer m_poll; ///< CONFIG_POLL_PERIOD, on the system clock
};

} // namespace quadrille::telemetry
