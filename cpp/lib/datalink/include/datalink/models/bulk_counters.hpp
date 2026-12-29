#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a bulk lane counted since it was made */
struct BulkCounters
{
    std::uint32_t sent{};       ///< Blocks given to a link, those sent again included
    std::uint32_t resent{};     ///< Blocks sent again: lost on the hop, or their acknowledgement
    std::uint32_t received{};   ///< Blocks received whole, for the first time
    std::uint32_t duplicates{}; ///< Blocks received again, dropped
    std::uint32_t droppedCrc{}; ///< Blocks received whose payload was damaged
    std::uint32_t noPlace{};    ///< Blocks received with no slot free, no stream, no owner to
                                ///< give them to, or past the window of their stream: their
                                ///< sender keeps them
    std::uint32_t letGo{};      ///< Blocks relayed whose place was taken before the acknowledgement
    std::uint32_t missing{};    ///< Blocks that will never come: a node before restarted with them,
                                ///< or let go of them
};

} // namespace quadrille::datalink
