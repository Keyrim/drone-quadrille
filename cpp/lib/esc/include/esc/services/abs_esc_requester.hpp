#pragma once

#include <cstddef>

namespace quadrille::esc
{

/**
 * @brief What can ask an output of the ESC for its telemetry
 *
 * A request is one for one frame: it changes no command, starts no frame and does not restart the
 * hold of the commands.
 */
class AbsEscRequester
{
  public:
    /**
     * @brief Ask an output for its telemetry, in the next frame that leaves, and in that one only
     * @details It takes the place of a request that waits. It is lost with its frame, when that one
     *          is cut.
     * @note From any thread, never from an interrupt; never waits.
     * @param output The output, from 0 to ESC_OUTPUTS - 1, checked with an assertion
     */
    virtual void request(std::size_t output) = 0;

  protected:
    /** @brief No object is destroyed through this interface */
    ~AbsEscRequester() = default;
};

} // namespace quadrille::esc
