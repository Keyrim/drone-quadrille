#pragma once

#include "sim/services/abs_step_queue.hpp"

#include <act_ao/abs_active_object.hpp>
#include <act_ao/abs_active_object_handler.hpp>
#include <act_os/assert.hpp>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>

namespace quadrille::sim
{

/**
 * @brief An active object with no thread of its own: its messages are handled in the step of the
 *        simulation, which SimManager runs
 * @note Given to a manager in place of an act::ao::ActiveObject. A post is safe from any thread;
 * one from outside the step, a timer of the system clock for instance, waits for the next step. It
 * allocates: on the laptop only.
 * @tparam TMsg The type of the messages
 * @tparam CAPACITY The most messages it holds, the one being handled included
 */
template <typename TMsg, std::size_t CAPACITY>
class StepActiveObject final : public act::ao::AbsActiveObject<TMsg>, public AbsStepQueue
{
    static_assert(CAPACITY > 0, "an active object holds one message at least");

  public:
    /**
     * @brief Give the handler; nothing runs before the first step, which calls its onStart() before
     *        the first message, even one posted before
     * @note Called once, before SimManager::startSteps().
     * @param handler What handles the messages; it must live until SimManager::stop() returns
     */
    void start(act::ao::AbsActiveObjectHandler<TMsg> &handler)
    {
        m_handler = &handler;
    }

    /** @brief Call onStart() at the first call, then handle the messages until none waits
     *  @return Whether there was one */
    bool runUntilIdle() override
    {
        ACT_OS_ASSERT(m_handler != nullptr && "start() comes before the first step");
        if (!m_isStarted)
        {
            m_isStarted = true;
            m_handler->onStart();
        }
        bool hasHandled = false;
        while (const TMsg *msg = front())
        {
            // In its place, freed afterwards: it counts in the capacity while it is handled.
            m_handler->handle(*msg);
            hasHandled = true;
            const std::scoped_lock guard{m_mutex};
            m_queue.pop_front();
        }
        return hasHandled;
    }

    /** @brief See AbsActiveObject */
    [[nodiscard]] std::uint32_t refusedCount() const override
    {
        const std::scoped_lock guard{m_mutex};
        return m_refused;
    }

  private:
    /** @return The oldest message, which stays in its place while others are posted; null when none
     *          waits */
    [[nodiscard]] const TMsg *front() const
    {
        const std::scoped_lock guard{m_mutex};
        return m_queue.empty() ? nullptr : &m_queue.front();
    }

    bool doPostEvent(const TMsg &msg) override
    {
        const std::scoped_lock guard{m_mutex};
        if (m_queue.size() >= CAPACITY)
        {
            ++m_refused;
            return false;
        }
        m_queue.push_back(msg);
        return true;
    }

  private:
    // Of the thread of the step, but for start(), called before the first one.
    act::ao::AbsActiveObjectHandler<TMsg> *m_handler{nullptr};
    bool m_isStarted{false};

    /** @brief Held by each access to the queue and to the count, never while a message is handled
     */
    mutable std::mutex m_mutex;
    /** @brief The messages, the oldest first: a deque, whose messages do not move when one is added
     */
    std::deque<TMsg> m_queue;
    std::uint32_t m_refused{0};
};

} // namespace quadrille::sim
