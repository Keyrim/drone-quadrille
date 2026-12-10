#pragma once

#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief The times of a link layer, on the system clock; they depend on the transport, and are
 *        given to each link layer by its program
 */
struct LinkTiming
{
    time::Duration ackTimeout;         ///< The wait for the ACK of a DATA before it is sent again
    std::uint8_t retries;              ///< The most times a DATA is sent again
    time::Duration keepaliveAfter;     ///< The silence towards a neighbour up before a KEEPALIVE
    time::Duration neighbourLostAfter; ///< The silence from a neighbour up before it is down
    time::Duration beaconPeriod; ///< The period of the beacon, whether the neighbours are up or not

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
