#pragma once

#include <act_os/clock.hpp>

#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief The times of a link, on the system clock; they depend on the transport, and are given
 *        with each link by its program
 */
struct LinkTiming
{
    act::os::Clock::duration ackTimeout; ///< The wait for the ACK of a DATA before it is sent again
    std::uint8_t retries;                ///< The most times a DATA is sent again
    act::os::Clock::duration
        keepaliveAfter; ///< The silence towards a neighbour up before a KEEPALIVE
    act::os::Clock::duration
        neighbourLostAfter; ///< The silence from a neighbour up before it is down
    act::os::Clock::duration
        beaconPeriod; ///< The period of the beacon, whether the neighbours are up or not
    act::os::Clock::duration
        bulkRetry; ///< The wait before a bulk block with no acknowledgement goes again

    /**
     * @brief Tell whether the times hold together
     * @return True when a DATA lives, ackTimeout x (retries + 1), less than neighbourLostAfter, so
     *         its duplicates are forgotten only once it cannot come again, and when a KEEPALIVE
     *         goes out before the neighbour is lost
     */
    [[nodiscard]] constexpr bool isConsistent() const
    {
        return ackTimeout * (static_cast<int>(retries) + 1) < neighbourLostAfter &&
               keepaliveAfter < neighbourLostAfter;
    }
};

} // namespace quadrille::datalink
