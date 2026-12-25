#pragma once

#include "rc/linux/abs_rc_script_listener.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>

#include <atomic>
#include <cstddef>
#include <vector>

namespace quadrille
{

/** @brief Notes when each phase of a scripted flight starts, and when the last one ends, on the
 *         logical clock */
class PhaseTimes final : public rc::AbsRcScriptListener
{
  public:
    /**
     * @brief Constructor
     * @param logicalTimers The logical clock; it must outlive this
     */
    explicit PhaseTimes(const act::timer::AbsTimerManager &logicalTimers)
        : m_logicalTimers(logicalTimers)
    {
    }

    /** @copydoc rc::AbsRcScriptListener::onStepStarted */
    void onStepStarted(std::size_t /*step*/) override
    {
        m_times.push_back(m_logicalTimers.now());
    }

    /** @copydoc rc::AbsRcScriptListener::onScriptOver */
    void onScriptOver() override
    {
        m_times.push_back(m_logicalTimers.now());
        m_isOver.store(true);
    }

    /** @return Whether the last phase is over; from any thread */
    [[nodiscard]] bool isOver() const
    {
        return m_isOver.load();
    }

    /**
     * @brief Get when each phase was first given to rc, as FlightRecord::phases holds them
     * @note Once the thread of rc is stopped.
     * @return The times of the phases started, in their order, then that of the end of the last one
     *         when it is over
     */
    [[nodiscard]] const std::vector<act::os::Clock::time_point> &times() const
    {
        return m_times;
    }

  private:
    const act::timer::AbsTimerManager &m_logicalTimers;
    std::vector<act::os::Clock::time_point> m_times; ///< Of the thread of rc
    std::atomic<bool> m_isOver{false};
};

} // namespace quadrille
