#pragma once

#include "datalink/services/reliable_sender_base.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/** @brief What a send of EachOfTypeSender did: whether the message was kept, and by how many
 *         streams */
struct EachSendOutcome
{
    /** @brief OK once the message is encoded, whatever the streams did; else TOO_LARGE or
     *         NOT_LINKED, and no stream was offered it */
    ReliableSendResult result{ReliableSendResult::OK};
    std::uint32_t taken{}; ///< The streams that kept the message, one per node
    /** @brief The streams that refused it, full: each counted in ReliableCounters::refusedFull */
    std::uint32_t refused{};
    /** @note A node of the type with no stream, refused for no free stream or in the short window
     *        before the services are told it appeared, is counted in neither taken nor refused */
};

} // namespace quadrille::datalink
