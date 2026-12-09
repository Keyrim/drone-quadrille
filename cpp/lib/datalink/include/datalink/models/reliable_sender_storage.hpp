#pragma once

#include "datalink/models/reliable_record_slot.hpp"
#include "datalink/services/reliable_stream.hpp"

#include <span>

namespace quadrille::datalink
{

/**
 * @brief The memory of a sender of the reliable delivery: its streams, and the places of their
 *        records
 * @note Made by ReliableSenderBuffers; must outlive the sender.
 */
struct ReliableSenderStorage
{
    std::span<ReliableStream> streams; ///< The streams, one per destination at once
    /** @brief The places of the records, as many for each stream, in the order of the streams */
    std::span<ReliableRecordSlot> slots;
};

} // namespace quadrille::datalink
