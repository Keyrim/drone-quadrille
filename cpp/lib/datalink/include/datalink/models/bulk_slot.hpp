#pragma once

#include "act_os/clock.hpp"
#include "datalink/constants/bulk_constants.hpp"
#include "datalink/types/neighbour.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace quadrille::datalink
{

/** @brief Where a slot of a bulk lane is in its life */
enum class BulkSlotState : std::uint8_t
{
    FREE,    ///< Holds nothing: whoever moves it to FILLING owns it
    FILLING, ///< Being written, by the owner of open() or by a link
    READY,   ///< Written whole: for the thread of datalink, which owns it from here to FREE
    PENDING, ///< To send, or to send again
    SENT     ///< Sent, not acknowledged yet
};

/** @brief The place of one bulk block in a lane */
struct BulkSlot
{
    /** @brief Hands the slot from a thread to another: each reads the rest after it */
    std::atomic<BulkSlotState> state{BulkSlotState::FREE};
    bool isLocal{};                    ///< Filled by this node, not received
    std::uint8_t link{};               ///< The link it came by, when received
    std::uint32_t ticket{};            ///< The order the slots were filled in, modulo 2^32
    std::size_t size{};                ///< The bytes of the block, header included
    Neighbour from{};                  ///< The neighbour it came from, when received
    std::uint32_t sequence{};          ///< Its number in its start
    std::uint32_t sendNumber{};        ///< The order the blocks were sent in, modulo 2^32
    act::os::Clock::time_point sentAt; ///< When it was last sent
    std::array<std::uint8_t, BULK_BLOCK_SIZE> block{}; ///< The header, then the payload
};

} // namespace quadrille::datalink
