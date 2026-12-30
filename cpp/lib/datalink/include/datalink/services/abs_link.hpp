#pragma once

#include "datalink/models/transport_counters.hpp"
#include "datalink/types/neighbour.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::datalink
{

class AbsLinkListener;

/**
 * @brief A transport from a node to its neighbours: it sends a frame to one neighbour, or to
 *        every neighbour it reaches, and receives frames from any
 * @note The contract: onFrame() gives only whole, intact frames. What the transport frames (COBS,
 *       CRC) it checks itself, drops what fails and counts it in counters(). What the stack under
 *       the link drops is not counted.
 * @note One implementation per transport, each in its own files: the target of the program picks
 *       the ones it links (rules/coding-rules/cpp.md, CPP-10).
 * @note The listener is called only between start() and the return of stop().
 * @note A link that receives in a thread of its own gives each frame from it. A link that has no
 *       thread, whose bytes an interrupt only signals, tells the listener so with onReceiveDue(),
 *       and gives the frames in the thread of the listener, which calls receivePending().
 */
class AbsLink
{
  public:
    /** @brief Why start() failed */
    enum class StartResult : std::uint8_t
    {
        OK,         ///< The link sends and receives
        NO_SOCKET,  ///< The transport could not be opened
        NO_CONTEXT, ///< The thread or the task that receives could not be made
    };

    /** @brief Why send() failed */
    enum class SendResult : std::uint8_t
    {
        OK,     ///< The frame is handed to the transport, which may still lose it
        FAILED, ///< The transport refused the frame
    };

  public:
    /** @brief Destroyed through this interface by its owner */
    virtual ~AbsLink() = default;

  public:
    /**
     * @brief Open the transport, and give each frame received to the listener
     * @param listener Called for each frame received, until stop() returns
     * @return OK if the link runs, else why not
     */
    [[nodiscard]] virtual StartResult start(AbsLinkListener &listener) = 0;

    /**
     * @brief Stop receiving, and close the transport
     * @note Returns once no call of the listener runs and none will come; nothing when not
     *       started.
     */
    virtual void stop() = 0;

    /**
     * @brief Give the listener the frames received since the last call, in the thread of the
     *        caller; does nothing for a link that receives in a thread of its own
     * @note Called by the thread of the listener: after each AbsLinkListener::onReceiveDue(), and
     *       at each of its turns. Never at once with itself, nor from an interrupt.
     */
    virtual void receivePending() = 0;

    /**
     * @brief Send a frame to a neighbour; never waits for it
     * @note Called by one thread at a time, never from an interrupt.
     * @param to The neighbour, as onFrame() gave it
     * @param frame The bytes to send, 1 to FRAME_SIZE
     * @return OK when the frame is handed to the transport, else why not
     */
    [[nodiscard]] virtual SendResult send(Neighbour to, std::span<const std::uint8_t> frame) = 0;

    /**
     * @brief Send a frame to every neighbour the transport reaches without knowing it; never
     *        waits for them
     * @note Called as send() is, never at once with it.
     * @param frame The bytes to send, 1 to FRAME_SIZE
     * @return OK when the frame is handed to the transport, else why not
     */
    [[nodiscard]] virtual SendResult broadcast(std::span<const std::uint8_t> frame) = 0;

    /**
     * @brief Send what the link holds; called by the thread that sends, at the end of each of its
     *        turns
     * @return The frames the transport refused since the last flush that send() had answered OK
     */
    [[nodiscard]] virtual std::size_t flush() = 0;

    /**
     * @brief Get what the link itself dropped before it gave a frame
     * @return The counts since start()
     */
    [[nodiscard]] virtual TransportCounters counters() const = 0;
};

} // namespace quadrille::datalink
