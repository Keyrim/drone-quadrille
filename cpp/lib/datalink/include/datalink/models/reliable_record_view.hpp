#pragma once

#include <cstdint>
#include <span>

namespace quadrille::datalink
{

/** @brief A record of the reliable delivery, as sent or received; its payload is not owned */
struct ReliableRecordView
{
    std::uint32_t senderStart{};           ///< The start number of the sender
    std::uint32_t number{};                ///< Its number in the stream of its type, from 1
    std::uint32_t oldestHeld{};            ///< The oldest number the sender still holds
    std::uint32_t messageId{};             ///< The id of the message it holds
    std::span<const std::uint8_t> payload; ///< The encoded message, valid only during the call
};

} // namespace quadrille::datalink
