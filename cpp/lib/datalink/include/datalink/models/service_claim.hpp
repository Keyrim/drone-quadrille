#pragma once

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a service above the node layer is, as its claim says */
enum class ServiceKind : std::uint8_t
{
    RELIABLE_SENDER, ///< Keeps and sends the records of a message type until they are acknowledged
    RELIABLE_RECEIVER, ///< Delivers once each record of a message type, and acknowledges it
    BULK_LANE          ///< Carries the bulk blocks; one per manager, its id is 0
};

/**
 * @brief What a service claims in its manager: a second service of the same claim is refused
 * @note The manager compares claims, and reads nothing else in them.
 */
struct ServiceClaim
{
    ServiceKind kind{};        ///< What the service is
    std::uint32_t messageId{}; ///< The id of the message type it serves

    /** @brief Two claims are the same when their kind and their id are */
    bool operator==(const ServiceClaim &) const = default;
};

} // namespace quadrille::datalink
