#pragma once

#include "time/types/clocks.hpp"

#include <act_foundation/services/abs_manager.hpp>
#include <act_os/clock.hpp>

#include <atomic>
#include <cstdint>
#include <optional>

namespace quadrille::time
{

/**
 * @brief The display time of the node (docs/architecture/concepts.md#time): a time of the system
 *        clock plus the display offset, the time of Unix when the system clock was at zero
 * @note The clocks themselves are the timer managers of the program, which a component is given
 *       as Clocks. Callable from any thread.
 */
class TimeManager : public act::foundation::AbsManager
{
  public:
    /** @brief Constructor; the display offset is not known */
    TimeManager() = default;

    /** @brief Nothing special */
    ~TimeManager() override = default;

  public:
    /**
     * @brief Nothing to start
     * @return true
     */
    bool init() override;

    /**
     * @brief Get the time to show for a time of the system clock
     * @param systemTime A time of the system clock
     * @return The time plus the display offset; the time since the zero of the system clock while
     *         the offset is not known
     */
    [[nodiscard]] DisplayTime toDisplayTime(act::os::Clock::time_point systemTime) const;

    /**
     * @brief Set the display offset: the time of Unix when the system clock was at zero
     * @note Set at most once in a run of the program, once it is known: a later call is
     *       ignored, and the times already taken convert with it too.
     * @param offset The time since the epoch of Unix when the system clock was at zero
     */
    void setDisplayOffset(act::os::Clock::duration offset);

    /**
     * @brief Get the display offset, once it is known
     * @return The offset given to setDisplayOffset(); none until then
     */
    [[nodiscard]] std::optional<act::os::Clock::duration> displayOffset() const;

  private:
    /** @brief The steps of the display offset: published once, with no 64-bit atomic, which the
     *         boards have not */
    enum class OffsetState : std::uint8_t
    {
        UNKNOWN, ///< Not given yet: the offset is zero
        WRITING, ///< Being written by setDisplayOffset()
        KNOWN,   ///< Written: read without a lock
    };

    std::atomic<OffsetState> m_displayOffsetState{OffsetState::UNKNOWN};
    act::os::Clock::duration m_displayOffset{};
};

} // namespace quadrille::time
