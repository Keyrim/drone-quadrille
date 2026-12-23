#pragma once

#include "esc/models/esc_commands.hpp"

#include <cstdint>

namespace quadrille::esc
{

/**
 * @brief What carries the commands to the four motors
 *
 * Contract: a command holds until the next one, COMMAND_HOLD at most, then four stops.
 */
class AbsEscBackend
{
  public:
    /** @brief The outcome of start() */
    enum class StartResult : std::uint8_t
    {
        OK,
        BUSY,     ///< What it uses is taken already
        NO_OUTPUT ///< It has nothing to send on: a clock that does not suit, no topic
    };

    /** @brief The outcome of send() */
    enum class SendResult : std::uint8_t
    {
        OK,
        FAILED ///< The frames before did not leave
    };

    /**
     * @brief Start to send stops, until the first command
     * @return OK, or why it did not start
     */
    [[nodiscard]] virtual StartResult start() = 0;

    /**
     * @brief Take the next command; never waits
     * @param commands One command per motor, each from 0 to 1
     * @return OK, or FAILED if the frames before did not leave
     */
    [[nodiscard]] virtual SendResult send(const EscCommands &commands) = 0;

    /**
     * @brief Tells how many times the commands stopped, and the motors with them
     * @return The count since start()
     */
    [[nodiscard]] virtual std::uint32_t silences() const = 0;

  protected:
    /** @brief No backend is destroyed through this interface */
    ~AbsEscBackend() = default;
};

} // namespace quadrille::esc
