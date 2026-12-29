#pragma once

#include "datalink/models/transport_counters.hpp"
#include "datalink/services/abs_link.hpp"
#include "datalink/services/abs_link_listener.hpp"
#include "datalink/services/framing_decoder.hpp"
#include "datalink/types/link_kind.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/stream_frame.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief A link in memory between nodes, for the tests and the checks on the boards: a frame sent
 *        is given at once to the listener of the end it is sent to, a frame broadcast to the
 *        listener of every end joined, in the thread of the sender
 *
 * Two ends are joined by Connect(). An end shared by several, as the link of a ground with several
 * drones, is joined to each of them by Join(). An end set framed sends each frame as a byte stream
 * does, encoded by encodeStreamFrame(), and the end that receives it cuts it with its
 * FramingDecoder: a bit flipped on the way, by flipBitEvery(), is caught there, and counted in
 * its counters().
 * @note No GoogleTest and no allocation: the checks on the boards use it. Connected and framed at
 *       start-up; start(), stop(), setDown(), setRefusing() and dropNext() may be called from any
 *       thread: a frame sent to an end not started is lost, as the beacon of a node that starts
 *       before its neighbour. loseAtRandom() is for the tests that run every node in one thread:
 *       its generator is not shared safely.
 * @note The listener is called from inside send(): it queues the frame, and the caller gives it to
 *       its layer later, as the thread of datalink does (FrameInbox).
 */
class MemoryLink : public AbsLink
{
  public:
    /**
     * @brief Constructor
     * @param self The address of this end, which the other end hears the frames from
     */
    explicit MemoryLink(Neighbour self)
        : m_self(self)
    {
    }

    /** @brief Disconnect from the ends joined to it */
    ~MemoryLink() override
    {
        detach();
    }

    MemoryLink(const MemoryLink &) = delete;
    MemoryLink(MemoryLink &&) = delete;
    MemoryLink &operator=(const MemoryLink &) = delete;
    MemoryLink &operator=(MemoryLink &&) = delete;

    /**
     * @brief Join two ends, in place of the ends they were joined to
     * @note The ends they were joined to are detached: they hear nothing more from these two, and
     *       none reads a destroyed end.
     * @param first One end
     * @param second The other end
     */
    static void Connect(MemoryLink &first, MemoryLink &second)
    {
        first.detach();
        second.detach();
        first.addPeer(second);
        second.addPeer(first);
    }

    /**
     * @brief Join an end to an end shared by several, which keeps the ends it is joined to
     * @note The end is detached from the ends it was joined to.
     * @param shared The end shared, at most MAX_PEERS ends joined to it
     * @param end The end joined to it
     */
    static void Join(MemoryLink &shared, MemoryLink &end)
    {
        end.detach();
        shared.addPeer(end);
        end.addPeer(shared);
    }

    [[nodiscard]] StartResult start(AbsLinkListener &listener) override
    {
        m_listener.store(&listener);
        return StartResult::OK;
    }

    void stop() override
    {
        m_listener.store(nullptr);
    }

    /** @brief Does nothing: an end gives its frames in the thread that sends to it */
    void receivePending() override
    {
    }

    /**
     * @brief Give the frame to the end joined to this one that has the address `to`, if it listens
     * @note Counted by countSent() even when it is lost or refused.
     */
    [[nodiscard]] SendResult send(Neighbour to, std::span<const std::uint8_t> frame) override
    {
        const std::uint8_t kind = count(frame);
        if (m_refusing.load())
        {
            return SendResult::FAILED;
        }
        if (isLost(kind))
        {
            return SendResult::OK;
        }
        for (MemoryLink *peer : m_peers)
        {
            if (peer != nullptr && peer->m_self == to)
            {
                give(*peer, frame);
                break;
            }
        }
        return SendResult::OK;
    }

    /**
     * @brief Give the frame to every end joined to this one that listens, each copy lost as send()
     *        loses a frame
     * @note Counted once by countSent(), whatever the ends joined; refused as send() refuses.
     */
    [[nodiscard]] SendResult broadcast(std::span<const std::uint8_t> frame) override
    {
        const std::uint8_t kind = count(frame);
        if (m_refusing.load())
        {
            return SendResult::FAILED;
        }
        for (MemoryLink *peer : m_peers)
        {
            if (peer != nullptr && !isLost(kind))
            {
                give(*peer, frame);
            }
        }
        return SendResult::OK;
    }

    /** @brief Does nothing: each frame is given at once; always returns 0 */
    [[nodiscard]] std::size_t flush() override
    {
        return 0;
    }

    /**
     * @brief Get what the decoder of this end dropped of the encoded frames it received
     * @return All zeros when no encoded frame came: a frame in memory is never dropped
     */
    [[nodiscard]] TransportCounters counters() const override
    {
        return m_decoder.counters();
    }

    /**
     * @brief Send each frame encoded, as on a byte stream, from now on
     * @param framed True to encode them, false to give them as they are
     */
    void setFramed(bool framed)
    {
        m_framed = framed;
    }

    /**
     * @brief Flip one bit of every n-th frame sent encoded, in its middle, never into a delimiter
     * @param every n; 0 flips nothing
     * @note An encoded frame is not damaged again while it is among the last DAMAGED_MEMORY
     * damaged: a DATA sent again, with the same bytes, always comes through at its next send,
     * whatever the cadence of its retries against n. A count of frames alone would damage every
     *       send of a DATA whose retries come every multiple of n frames.
     */
    void flipBitEvery(std::size_t every)
    {
        m_flipEvery = every;
        m_framesSent = 0;
        m_damaged.fill(0);
        m_nextDamaged = 0;
    }

    /**
     * @brief Lose every frame sent while down
     * @param down True to lose them, false to send them again
     */
    void setDown(bool down)
    {
        m_down.store(down);
    }

    /**
     * @brief Refuse every frame sent or broadcast: send() and broadcast() answer FAILED, as a
     *        transport with no room left
     * @param refusing True to refuse them, false to take them again
     */
    void setRefusing(bool refusing)
    {
        m_refusing.store(refusing);
    }

    /**
     * @brief Lose the next frames sent of one kind; the frames of the other kinds go through
     * @param count How many
     * @param kind Their kind, the first byte of the frame
     */
    void dropNext(std::size_t count, LinkKind kind)
    {
        m_toDrop.store(0);
        m_dropKind.store(static_cast<std::uint8_t>(kind));
        m_toDrop.store(count);
    }

    /**
     * @brief Lose at random the frames sent of some kinds, from now on; the frames of the other
     *        kinds go through
     * @note Drawn by a generator of a fixed seed: a test that sends the same frames loses the
     *       same ones.
     * @param kinds The kinds lost at random; the earlier ones are forgotten
     * @param oneIn A frame of these kinds is lost one time in this many, on average; 0 loses none
     * @param seed The seed of the generator; 0 is taken as 1
     */
    void loseAtRandom(std::span<const LinkKind> kinds, std::uint32_t oneIn, std::uint32_t seed)
    {
        m_loseKinds.fill(false);
        for (const LinkKind kind : kinds)
        {
            m_loseKinds.at(static_cast<std::uint8_t>(kind)) = true;
        }
        m_loseOneIn = oneIn;
        m_random = seed == 0 ? 1 : seed;
    }

    /**
     * @brief Give a frame to the listener of this end, as if a neighbour sent it
     * @param from The neighbour it comes from
     * @param frame Any bytes
     */
    void inject(Neighbour from, std::span<const std::uint8_t> frame)
    {
        AbsLinkListener *const listener = m_listener.load();
        if (listener != nullptr)
        {
            listener->onFrame(from, frame);
        }
    }

    /**
     * @brief Count the frames sent of a kind, lost or not
     * @param kind The kind, the first byte of the frame
     * @return The count since the link was made
     */
    [[nodiscard]] std::size_t countSent(LinkKind kind) const
    {
        return m_sent.at(static_cast<std::uint8_t>(kind));
    }

    /** @brief The most ends joined to one end */
    static constexpr std::size_t MAX_PEERS = 4;

  private:
    /**
     * @brief Counts a frame sent
     * @return Its kind, its first byte; 0 for an empty frame
     */
    std::uint8_t count(std::span<const std::uint8_t> frame)
    {
        const std::uint8_t kind = frame.empty() ? 0 : frame.front();
        ++m_sent.at(kind);
        return kind;
    }

    /**
     * @brief Tell whether a frame sent is lost: the link down, lost at random, or one of the next
     *        to drop
     * @param kind Its kind, the first byte of the frame
     * @return True when it is lost; a frame to drop is then dropped
     */
    bool isLost(std::uint8_t kind)
    {
        if (m_down.load())
        {
            return true;
        }
        if (m_loseOneIn != 0 && m_loseKinds.at(kind) && nextRandom() % m_loseOneIn == 0)
        {
            return true;
        }
        if (kind == m_dropKind.load())
        {
            std::size_t toDrop = m_toDrop.load();
            while (toDrop > 0)
            {
                if (m_toDrop.compare_exchange_weak(toDrop, toDrop - 1))
                {
                    return true;
                }
            }
        }
        return false;
    }

    /** @brief Gives a frame to an end joined to this one, encoded or not, if it listens */
    void give(MemoryLink &peer, std::span<const std::uint8_t> frame)
    {
        AbsLinkListener *const listener = peer.m_listener.load();
        if (listener == nullptr)
        {
            return;
        }
        if (m_framed)
        {
            sendFramed(peer, *listener, frame);
        }
        else
        {
            listener->onFrame(m_self, frame);
        }
    }

    /** @brief Encodes a frame, flips a bit of it when its turn comes, and gives the bytes to the
     *         decoder of the end it is sent to, which gives the frames it cuts to its listener */
    void sendFramed(MemoryLink &peer,
                    AbsLinkListener &listener,
                    std::span<const std::uint8_t> frame)
    {
        std::array<std::uint8_t, framing::STREAM_FRAME_SIZE> encoded{};
        const std::size_t size = framing::encodeStreamFrame(frame, encoded);
        ++m_framesSent;
        if (m_flipEvery != 0 && m_framesSent % m_flipEvery == 0 && size > 1 &&
            !rememberDamaged(encoded))
        {
            // In the middle, before the delimiter; a bit that would make a 0x00 is the next one.
            std::uint8_t &byte = encoded.at((size - 1) / 2);
            byte ^= byte == 1 ? 2 : 1;
        }
        peer.m_decoder.feed(std::span<const std::uint8_t>(encoded).first(size),
                            [this, &listener](std::span<const std::uint8_t> decoded) {
                                listener.onFrame(m_self, decoded);
                            });
    }

    /** @brief Remember an encoded frame about to be damaged, by its hash
     * @return True when it is one of the last DAMAGED_MEMORY damaged: it is not damaged again
     */
    bool rememberDamaged(std::span<const std::uint8_t> encoded)
    {
        constexpr std::uint32_t FNV_OFFSET = 2166136261U;
        constexpr std::uint32_t FNV_PRIME = 16777619U;
        std::uint32_t hash = FNV_OFFSET;
        for (const std::uint8_t byte : encoded)
        {
            hash = (hash ^ byte) * FNV_PRIME;
        }
        hash |= 1U; // 0 is an empty place
        if (std::ranges::find(m_damaged, hash) != m_damaged.end())
        {
            return true;
        }
        m_damaged.at(m_nextDamaged) = hash;
        m_nextDamaged = (m_nextDamaged + 1) % DAMAGED_MEMORY;
        return false;
    }

    /** @brief The next number of the generator of loseAtRandom(), a xorshift of 32 bits */
    std::uint32_t nextRandom()
    {
        constexpr unsigned SHIFT_1 = 13;
        constexpr unsigned SHIFT_2 = 17;
        constexpr unsigned SHIFT_3 = 5;
        m_random ^= m_random << SHIFT_1;
        m_random ^= m_random >> SHIFT_2;
        m_random ^= m_random << SHIFT_3;
        return m_random;
    }

    /** @brief Leave the ends joined to this one; each forgets this one */
    void detach()
    {
        for (MemoryLink *&peer : m_peers)
        {
            if (peer != nullptr)
            {
                std::ranges::replace(peer->m_peers, this, nullptr);
                peer = nullptr;
            }
        }
    }

    /** @brief Joins an end to this one, in a free place; stops the program when none is free */
    void addPeer(MemoryLink &peer)
    {
        auto *const free = std::ranges::find(m_peers, nullptr);
        if (free == m_peers.end())
        {
            std::abort(); // a test joins more than MAX_PEERS ends to one: a bug of the test
        }
        *free = &peer;
    }

    /** @brief One count per value of the first byte of a frame; an empty frame counts as 0 */
    static constexpr std::size_t KINDS = 256;

    Neighbour m_self;
    std::array<MemoryLink *, MAX_PEERS> m_peers{};
    /** @brief Read by the thread of an end joined to this one: set by start(), while it may send */
    std::atomic<AbsLinkListener *> m_listener{nullptr};
    std::atomic<bool> m_down{false};
    std::atomic<bool> m_refusing{false};
    std::atomic<std::size_t> m_toDrop{0};
    std::atomic<std::uint8_t> m_dropKind{0};
    std::array<std::size_t, KINDS> m_sent{};
    std::array<bool, KINDS> m_loseKinds{}; ///< The kinds loseAtRandom() loses
    std::uint32_t m_loseOneIn{0};          ///< One frame of those kinds lost in this many
    std::uint32_t m_random{1};             ///< The state of the generator of loseAtRandom()
    bool m_framed{false};
    std::size_t m_flipEvery{0};
    std::size_t m_framesSent{0};
    static constexpr std::size_t DAMAGED_MEMORY =
        8; ///< The damaged encoded frames not damaged again
    std::array<std::uint32_t, DAMAGED_MEMORY> m_damaged{}; ///< Their hashes
    std::size_t m_nextDamaged{0};
    std::array<std::uint8_t, FramingDecoder::DECODER_BUFFER_SIZE> m_decoderBuffer{};
    FramingDecoder m_decoder{m_decoderBuffer}; ///< Cuts the encoded frames sent to this end
};

} // namespace quadrille::datalink
