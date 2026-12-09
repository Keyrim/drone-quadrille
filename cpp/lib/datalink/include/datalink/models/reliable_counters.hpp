#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a reliable delivery refused or dropped, since it was made */
struct ReliableCounters
{
    std::uint32_t refusedFull{};   ///< Records refused by the sender: its buffer was full
    std::uint32_t droppedTooFar{}; ///< Records dropped by the receiver: past its window
    std::uint32_t receiversFull{}; ///< Records dropped by the receiver: no place for their stream
    /** @brief Records dropped by the sender: their target was forgotten from the table */
    std::uint32_t droppedForgotten{};
    /** @brief Records refused by the sender: their destination was not in the table */
    std::uint32_t refusedUnknownNode{};
    /** @brief Records refused by the sender: no stream was free for a new destination */
    std::uint32_t refusedNoStream{};
};

} // namespace quadrille::datalink
