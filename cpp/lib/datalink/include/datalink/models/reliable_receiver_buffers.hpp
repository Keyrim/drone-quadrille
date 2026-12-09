#pragma once

#include "datalink/models/reliable_receive_state.hpp"

#include <array>
#include <cstddef>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief The memory of a ReliableReceiver, of the size a program chooses, held by value
 * @note A member of the owner of the receiver, made before the receiver and outliving it.
 * @tparam STREAMS The streams received at once: one per node that may send records of the type
 */
template <std::size_t STREAMS>
class ReliableReceiverBuffers
{
    static_assert(STREAMS >= 1, "a receiver receives at least one stream");

  public:
    /**
     * @brief Get the memory to give to DatalinkManager::receiveReliable()
     * @return The places of the streams
     */
    [[nodiscard]] std::span<ReliableReceiveState> streams()
    {
        return m_streams;
    }

  private:
    std::array<ReliableReceiveState, STREAMS> m_streams{};
};

} // namespace quadrille::datalink
