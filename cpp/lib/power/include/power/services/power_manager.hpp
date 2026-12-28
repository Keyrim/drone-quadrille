#pragma once

#include "diag/services/logger.hpp"
#include "esc/models/esc_answer_counts.hpp"
#include "esc/models/esc_commands.hpp"
#include "power/types/power_event.hpp"
#include "power/types/power_state.hpp"
#include "telemetry/services/telemetry_group.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_foundation/services/abs_manager.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <variant>

namespace quadrille::diag
{
class DiagManager;
class LogStream;
} // namespace quadrille::diag

namespace quadrille::esc
{
class EscManager;
} // namespace quadrille::esc

namespace quadrille::power
{

/**
 * @brief The power of the drone: the turns of the reports of the ESC made at a steady pace, the
 *        voltage of the battery taken from each round of them, its state kept (STARTING,
 *        MEASURING, LOST), the voltage published
 * @note The handler of an active object it is given: init() and the call of its timer only post
 *       an event to it; its thread makes the turns, so it is the one that calls
 *       EscManager::turnReports().
 * @note Under the node `power` of telemetry, the group `battery` (10 Hz), channel `voltage` (V),
 *       carries the mean voltage of each round of TURNS_PER_ROUND turns, at the logical time of
 *       the last one. A round with no voltage publishes nothing.
 */
class PowerManager : public act::foundation::AbsManager,
                     public act::ao::AbsActiveObjectHandler<PowerEvent>
{
  public:
    /** @brief The events the object of power holds: two of each kind; a program declares its
     *         object with it. The turn due is a wake-up, kept at one by a flag: it does not fill
     *         the queue */
    static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<PowerEvent>;

    // One event of each kind may wait, plus the one handled.
    static_assert(QUEUE_CAPACITY >= std::variant_size_v<PowerEvent> + 1);

  public:
    /**
     * @brief Constructor
     * @param clocks The timer managers: the system clock times the turns, the logical clock the
     *        samples; each must outlive the manager
     * @param diag The logs; must outlive the manager
     * @param parent The node of telemetry the node `power` is made under, before the first
     *        configuration of telemetry is applied, else its group is refused; its tree must
     *        outlive the manager
     * @param events The active object whose handler is the manager, started by the program once
     *        init() succeeded; must outlive the manager
     * @param esc The ESC, its init() succeeded, its reports not started; must outlive the manager
     */
    PowerManager(time::Clocks clocks,
                 diag::DiagManager &diag,
                 telemetry::TelemetryNode &parent,
                 act::ao::AbsActiveObject<PowerEvent> &events,
                 esc::EscManager &esc);

    /** @brief Nothing special */
    ~PowerManager() override = default;

    PowerManager(const PowerManager &) = delete;
    PowerManager(PowerManager &&) = delete;
    PowerManager &operator=(const PowerManager &) = delete;
    PowerManager &operator=(PowerManager &&) = delete;

  public:
    /**
     * @brief Start the reports of the ESC, and post the start
     * @note Called once, before the object starts. The ESC is first asked BOOT_DELAY after the
     *       thread of the object takes the start.
     * @return false when the reports did not start, the reason logged by the ESC; else true,
     *         whether the ESC is powered or not
     */
    bool init() override;

    /**
     * @brief Handle an event, in the thread of the object, in the order they came
     * @note A call of the timer started again since is dropped.
     * @param event The event
     */
    void handle(const PowerEvent &event) override;

  private:
    /** @brief The answers dropped of the four outputs together, by reason */
    struct Drops
    {
        std::uint32_t none{0};          ///< No byte came
        std::uint32_t wrongSize{0};     ///< A wrong size
        std::uint32_t wrongChecksum{0}; ///< A wrong checksum
        std::uint32_t allZero{0};       ///< Every byte at 0
    };

    /**
     * @brief The answers dropped since the start
     * @param counts The counts of the outputs
     * @return Their sum, by reason
     */
    [[nodiscard]] static Drops DropsOf(const esc::EscCounts &counts);

    /**
     * @brief From the call of the timer: post the turn due unless one waits
     * @note A wake-up: a refusal is counted by the object, and clears the flag, so that the next
     *       turn due is posted.
     * @param start The number of the start of the call
     */
    void postTurnDue(act::timer::Timer::StartId start);

    /**
     * @brief Leave the ESC its time to boot
     * @param start The start, posted by init()
     */
    void take(const PowerStart &start);

    /**
     * @brief Make a turn, and end the round at its last one; the first turn starts the periodic
     *        timer of the next ones
     * @param turnDue The call of the timer, with the number of its start
     */
    void take(const PowerTurnDue &turnDue);

    /** @brief Log the first answer dropped since MEASURING was entered, with its reason and its
     *         output */
    void logFirstDrop();

    /**
     * @brief Append the answers dropped, by reason, since the last round with a voltage, or since
     *        the start with none
     * @param line The line of log they end
     */
    void appendDrops(diag::LogStream &line) const;

    /** @brief Publish the voltage of the round, if it has one, and follow the state */
    void endRound();

    /**
     * @brief Enter MEASURING if not there yet, with a round that has a voltage
     * @param voltage The voltage of the round, in V
     */
    void onVoltage(float voltage);

    /** @brief Count a round with no voltage: it may be said, or lose the voltage */
    void onNoVoltage();

  private:
    time::Clocks m_clocks;
    diag::Logger m_logger;
    act::ao::AbsActiveObject<PowerEvent> &m_events;
    esc::EscManager &m_esc;

    telemetry::TelemetryNode m_node;     ///< `power`, above the group
    telemetry::TelemetryGroup m_battery; ///< The voltage of the battery

    /** @brief Whether a turn due waits in the queue: set by the call of the timer, cleared when
     *         it is handled or refused */
    std::atomic<bool> m_turnDueWaits{false};

    bool m_isAsking{false};   ///< Whether the first turn was made
    std::uint32_t m_turns{0}; ///< The turns made of the round that runs
    PowerState m_state{PowerState::STARTING};
    std::uint32_t m_silentRounds{0}; ///< The rounds with no voltage in a row
    float m_lastVoltage{0.0F};       ///< The voltage of the last round that had one, in V
    Drops m_drops;                   ///< The answers dropped at the last turn
    /** @brief The answers dropped of each output at the last turn, all reasons together */
    std::array<std::uint32_t, esc::ESC_OUTPUTS> m_droppedOf{};
    Drops m_dropsAtVoltage; ///< The answers dropped at the last round with a voltage
    /** @brief Whether a dropped answer was logged since MEASURING was entered: the next ones are
     *         not */
    bool m_isDropLogged{false};

    // The timer last: destroyed first, waiting for its call in progress, before what the call uses.
    act::timer::Timer m_turnTimer; ///< BOOT_DELAY once, then TURN_PERIOD, on the system clock
};

} // namespace quadrille::power
