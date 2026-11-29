#pragma once

#include "time/services/abs_wake_up_listener.hpp"
#include "time/services/scheduled_call.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/services/abs_service.hpp>

#include <cstdint>
#include <optional>

namespace quadrille::time
{

class AbsClockDriver;

/**
 * @brief The calls armed on one clock: keeps them in the order of their deadlines, and makes
 *        them when the clock driver wakes it up
 * @note The same on every node: what differs is in the clock driver.
 */
class ClockService : public act::foundation::AbsService, public AbsWakeUpListener
{
  public:
    /**
     * @brief Constructor
     * @param driver The driver of the clock; must outlive the service
     */
    explicit ClockService(AbsClockDriver &driver);

    /** @brief Stops the driver: no call is made once the service is gone */
    ~ClockService() override;

    ClockService(const ClockService &) = delete;
    ClockService(ClockService &&) = delete;
    ClockService &operator=(const ClockService &) = delete;
    ClockService &operator=(ClockService &&) = delete;

  public:
    /**
     * @brief Start the driver of the clock
     * @return true if the driver started, false otherwise
     */
    bool init() override;

    /**
     * @brief Get the current time of the clock
     * @note Callable from an interrupt.
     * @return The time of the clock
     */
    [[nodiscard]] Duration now() const;

    /**
     * @brief Arm a call, in place of its current deadline if armed
     * @param call The call
     * @param delay From now to the first deadline; a deadline beyond the range of the clock is
     *              kept at its end, never reached
     * @param period Between two deadlines; zero for a call made once
     */
    void arm(detail::ScheduledCall &call, Duration delay, Duration period);

    /**
     * @brief Disarm a call; nothing if it is not armed
     * @param call The call
     */
    void disarm(detail::ScheduledCall &call);

    /**
     * @brief Test if a call is armed
     * @param call The call
     * @return True if armed
     */
    [[nodiscard]] bool isArmed(const detail::ScheduledCall &call) const;

    /**
     * @brief Get the number of periods a call missed since it was armed
     * @param call The call
     * @return The number of deadlines skipped
     */
    [[nodiscard]] std::uint32_t missedPeriods(const detail::ScheduledCall &call) const;

    /** @brief Make every call whose deadline is reached, in the order of their deadlines */
    void onWakeUp() override;

  private:
    /** @brief Insert a call in the list, in the order of the deadlines; with the lock held */
    void insert(detail::ScheduledCall &call);

    /** @brief Remove a call from the list; with the lock held */
    void remove(detail::ScheduledCall &call);

    /** @brief Give the next deadline to the driver; with the lock held */
    void updateWakeUp();

    /**
     * @brief Take the first call whose deadline is reached, and arm it again if periodic; with
     *        the lock held
     * @param now The current time of the clock
     * @return What to call, or none
     */
    [[nodiscard]] std::optional<detail::Callback> popDue(Duration now);

  private:
    AbsClockDriver &m_driver;
    detail::ScheduledCall *m_first{nullptr};
};

} // namespace quadrille::time
