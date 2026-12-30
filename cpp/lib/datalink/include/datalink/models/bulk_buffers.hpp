#pragma once

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/models/bulk_slot.hpp"
#include "datalink/services/bulk_receive_stream.hpp"

#include <array>
#include <cstddef>
#include <span>

namespace quadrille::datalink
{

/** @brief The memory of a bulk lane, as the lane takes it */
struct BulkStorage
{
    std::span<BulkSlot> slots;             ///< The blocks it holds at once
    std::span<BulkReceiveStream> receives; ///< One per start of a node it receives from
};

/**
 * @brief The memory of a bulk lane, of the size the program chooses
 * @tparam SLOTS The blocks held at once, 1 to MAX_BULK_SLOTS
 * @tparam ORIGINS The nodes whose blocks are received at once; 0 on a node that only sends
 */
template <std::size_t SLOTS, std::size_t ORIGINS>
class BulkBuffers
{
    static_assert(SLOTS >= 1 && SLOTS <= MAX_BULK_SLOTS,
                  "an acknowledgement tells MAX_BULK_SLOTS blocks apart");

  public:
    /**
     * @brief Get the memory, for one lane
     * @return The places, valid as long as the buffers
     */
    [[nodiscard]] BulkStorage storage()
    {
        return {.slots = m_slots, .receives = m_receives};
    }

  private:
    std::array<BulkSlot, SLOTS> m_slots{};
    std::array<BulkReceiveStream, ORIGINS> m_receives{};
};

} // namespace quadrille::datalink
