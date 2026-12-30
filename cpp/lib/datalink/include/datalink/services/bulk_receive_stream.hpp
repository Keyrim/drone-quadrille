#pragma once

#include "act_os/clock.hpp"
#include "datalink/models/bulk_ack.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/services/sequence_window.hpp"
#include "datalink/types/neighbour.hpp"

#include <cstdint>

namespace quadrille::datalink
{

/**
 * @brief The bulk blocks a lane received of one start of a node: which numbers came, and what is to
 *        acknowledge
 * @note Pure logic, with no lock: of the thread of datalink only.
 */
class BulkReceiveStream
{
  public:
    /** @brief What a block received is */
    enum class TakeResult : std::uint8_t
    {
        NEW,       ///< Its number had not come
        DUPLICATE, ///< Its number had come, or was given up
        TOO_FAR    ///< Past the window of the stream: not recorded
    };

  public:
    /**
     * @brief Start again for a start of a node: nothing came yet
     * @param origin The node
     * @param start Its start number
     */
    void open(NodeId origin, std::uint32_t start);

    /**
     * @brief Tell whether the stream is of a start of a node
     * @param origin The node
     * @param start Its start number
     * @return true when open() was last called for it
     */
    [[nodiscard]] bool isOf(NodeId origin, std::uint32_t start) const;

    /**
     * @brief Record the number of a block received
     * @param header The header of the block, whose `behind` tells the numbers that never come
     * @param now The time on the system clock
     * @return Whether it is new, and recorded
     */
    TakeResult take(const BulkHeader &header, act::os::Clock::time_point now);

    /**
     * @brief Take the count of the numbers given up since the last call
     * @return The blocks that will never come
     */
    [[nodiscard]] std::uint32_t takeMissing();

    /**
     * @brief Make the acknowledgement of what came, `room` left to the lane
     * @return The acknowledgement
     */
    [[nodiscard]] BulkAck ack() const;

  public:
    // What the lane keeps beside the numbers.
    bool used{false};                        ///< Of a node
    std::uint8_t link{};                     ///< The link its last block came by
    Neighbour from{};                        ///< The neighbour its last block came from
    act::os::Clock::time_point lastHeard;    ///< When its last block came
    bool ackDue{false};                      ///< Its acknowledgement goes at this turn
    std::uint32_t unacked{0};                ///< The blocks come since the last acknowledgement
    act::os::Clock::time_point firstUnacked; ///< When the first of them came
    std::uint32_t toldRoom{0};               ///< The room its last acknowledgement told
    std::uint32_t untoldMissing{0};          ///< The blocks given up, not told to the owner yet

  private:
    NodeId m_origin{};
    std::uint32_t m_start{};
    bool m_isNumbered{false}; ///< A block came: m_next is known
    std::uint32_t m_next{};   ///< The first number not received
    SequenceWindow m_window;  ///< The numbers received, from m_next on
    std::uint32_t m_missing{};
};

} // namespace quadrille::datalink
