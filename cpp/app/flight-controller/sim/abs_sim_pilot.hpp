#pragma once

#include <cstdint>

namespace quadrille::rc
{
class AbsRcBackend;
} // namespace quadrille::rc

namespace quadrille
{

/** @brief Who flies a simulated drone: it gives rc its radio, and says when the flight is over */
class AbsSimPilot
{
  public:
    /** @brief What look() answers */
    enum class Look : std::uint8_t
    {
        GOES_ON, ///< The program goes on
        OVER,    ///< The flight is over: the program ends
        FAILED   ///< The flight cannot go on, its reason logged: the program ends in failure
    };

    /** @brief Destroyed through this interface by its owner, once stop() returned */
    virtual ~AbsSimPilot() = default;

    /**
     * @brief Get the radio that rc takes its frames from
     * @return The backend, which lives as long as the pilot
     */
    [[nodiscard]] virtual rc::AbsRcBackend &radio() = 0;

    /**
     * @brief End the beat of the radio: once it returned, the radio tells rc nothing more
     * @note Called in main(), once no step of the simulation runs any more, and before rc is
     *       destroyed.
     */
    virtual void stop() = 0;

    /**
     * @brief Look at where the flight is
     * @note Called in main() every 100 ms of real time, once the steps of the simulation are
     *       started; no more after an answer that is not GOES_ON.
     * @param isConfigured Whether telemetry has applied a configuration of the ground
     * @return Whether the program goes on
     */
    [[nodiscard]] virtual Look look(bool isConfigured) = 0;
};

} // namespace quadrille
