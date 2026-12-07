#pragma once

#include "time/services/clock_service.hpp"
#include "time/services/scheduled_call.hpp"
#include "time/services/timeout.hpp"
#include "time/services/timer.hpp"
#include "time/types/clocks.hpp"

#include <act_foundation/services/abs_manager.hpp>

#include <atomic>
#include <cstdint>
#include <optional>
#include <type_traits>

namespace quadrille::time
{

class AbsClockDriver;

/**
 * @brief The time of the system: the two clocks, the countdowns and the periodic calls on each,
 *        and the display time (docs/architecture/concepts.md#time)
 * @note The countdowns and the periodic calls are made in the context of the clock drivers.
 */
class TimeManager : public act::foundation::AbsManager
{
  public:
    /**
     * @brief Constructor
     * @param systemDriver The driver of the system clock; must outlive the manager
     * @param logicalDriver The driver of the logical clock; must outlive the manager
     */
    TimeManager(AbsClockDriver &systemDriver, AbsClockDriver &logicalDriver);

    /** @brief Nothing special */
    ~TimeManager() override = default;

  public:
    /**
     * @brief Start the drivers of both clocks
     * @return true if both started, false otherwise
     */
    bool init() override;

    /**
     * @brief Get the current time of a clock
     * @note Callable from an interrupt.
     * @return The current time of TClock
     */
    template <Clock TClock>
    [[nodiscard]] TimePoint<TClock> now() const
    {
        return TimePoint<TClock>{service<TClock>().now()};
    }

    /**
     * @brief Make a countdown on a clock, which calls a method of an object
     * @note At start-up: the countdown is a member of the object, made with it.
     * @param object The object whose method is called; must outlive the countdown
     * @return The countdown, stopped
     */
    template <Clock TClock, auto Method>
    [[nodiscard]] Timeout createTimeout(typename detail::MethodClass<Method>::Type &object)
    {
        return Timeout{service<TClock>(), detail::makeCallback<Method>(object)};
    }

    /**
     * @brief Make a periodic call on a clock, of a method of an object
     * @note At start-up: the periodic call is a member of the object, made with it.
     * @param object The object whose method is called; must outlive the periodic call
     * @return The periodic call, stopped
     */
    template <Clock TClock, auto Method>
    [[nodiscard]] Timer createTimer(typename detail::MethodClass<Method>::Type &object)
    {
        return Timer{service<TClock>(), detail::makeCallback<Method>(object)};
    }

    /**
     * @brief Get the time to show for a time of the system clock
     * @param time A time of the system clock
     * @return The time plus the display offset; the time since the start of the program while
     *         the offset is not known
     */
    [[nodiscard]] DisplayTime toDisplayTime(TimePoint<SystemClock> time) const;

    /**
     * @brief Set the display offset: the time of Unix at the start of the system clock
     * @note Set at most once in a run of the program, once it is known: a later call is
     *       ignored, and the times already taken convert with it too.
     * @param offset The time since the epoch of Unix when the system clock was at zero
     */
    void setDisplayOffset(Duration offset);

    /**
     * @brief Get the display offset, once it is known
     * @return The offset given to setDisplayOffset(); none until then
     */
    [[nodiscard]] std::optional<Duration> displayOffset() const;

  private:
    /** @brief Get the clock service of a clock */
    template <Clock TClock>
    [[nodiscard]] ClockService &service()
    {
        if constexpr (std::is_same_v<TClock, SystemClock>)
        {
            return m_systemService;
        }
        else
        {
            return m_logicalService;
        }
    }

    /** @brief Get the clock service of a clock */
    template <Clock TClock>
    [[nodiscard]] const ClockService &service() const
    {
        if constexpr (std::is_same_v<TClock, SystemClock>)
        {
            return m_systemService;
        }
        else
        {
            return m_logicalService;
        }
    }

  private:
    ClockService m_systemService;
    ClockService m_logicalService;
    /** @brief The steps of the display offset: published once, with no 64-bit atomic, which the
     *         boards have not */
    enum class OffsetState : std::uint8_t
    {
        UNKNOWN, ///< Not given yet: the offset is zero
        WRITING, ///< Being written by setDisplayOffset()
        KNOWN,   ///< Written: read without a lock
    };

    std::atomic<OffsetState> m_displayOffsetState{OffsetState::UNKNOWN};
    Duration m_displayOffset{};
};

} // namespace quadrille::time
