#pragma once

#include "datalink/models/reliable_record_slot.hpp"
#include "datalink/models/reliable_sender_storage.hpp"
#include "datalink/services/reliable_stream.hpp"

#include <array>
#include <cstddef>

namespace quadrille::datalink
{

/**
 * @brief The memory of a sender of the reliable delivery, of the size a program chooses, held by
 *        value
 * @note A member of the owner of the sender, made before the sender and outliving it. A record
 *       held takes about RELIABLE_PAYLOAD_SIZE bytes and a few more.
 * @tparam STREAMS The destinations sent to at once, one stream each
 * @tparam SLOTS The records each stream holds until its destination acknowledges them
 */
template <std::size_t STREAMS, std::size_t SLOTS>
class ReliableSenderBuffers
{
    static_assert(STREAMS >= 1, "a sender sends to at least one destination");
    static_assert(SLOTS >= 1, "a stream holds at least one record");

  public:
    /**
     * @brief Get the memory to give to the sender
     * @return The streams, and SLOTS places of records per stream
     */
    [[nodiscard]] ReliableSenderStorage storage()
    {
        return ReliableSenderStorage{.streams = m_streams, .slots = m_slots};
    }

  private:
    std::array<ReliableStream, STREAMS> m_streams{};
    std::array<ReliableRecordSlot, STREAMS * SLOTS> m_slots{};
};

} // namespace quadrille::datalink
