#pragma once

#include "block_inbox.hpp"
#include "memory_link.hpp"
#include "recording_link_layer_listener.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/in_flight_frame.hpp"
#include "datalink/models/link_layer_storage.hpp"
#include "datalink/models/link_timing.hpp"
#include "datalink/models/neighbour_entry.hpp"
#include "datalink/services/link_layer.hpp"
#include "datalink/types/neighbour.hpp"
#include "time/types/clocks.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <span>

namespace quadrille::datalink
{

/**
 * @brief Two link layers over a pair of MemoryLink, for the tests: each beacons, and greets the
 *        other once it hears it, as two nodes on any link
 *
 * Each end queues the blocks its link receives in a BlockInbox; pump() gives them to the layer of
 * the end, in turn, until none is left. A layer is so never called from inside its own calls. The
 * time is given by the test. A layer is made again with makeA() or makeB(), as a node that
 * restarts, on the same link and the same listener, which is cleared.
 */
struct LinkLayerPair
{
    /** @brief The address of A on its link, which B hears it from */
    static constexpr Neighbour A_ADDRESS = 0x0A;
    /** @brief The address of B on its link, which A hears it from */
    static constexpr Neighbour B_ADDRESS = 0x0B;
    /** @brief The start number of A, unless made again with another */
    static constexpr std::uint32_t A_START = 0xA1;
    /** @brief The start number of B, unless made again with another */
    static constexpr std::uint32_t B_START = 0xB1;
    /** @brief The index of the link layer of A in its node */
    static constexpr std::uint8_t A_INDEX = 0;
    /** @brief The index of the link layer of B in its node */
    static constexpr std::uint8_t B_INDEX = 1;
    /** @brief The neighbours each end knows at most, unless made with fewer */
    static constexpr std::size_t NEIGHBOURS = 4;
    /** @brief The DATA in flight on each end at most */
    static constexpr std::size_t IN_FLIGHT = NEIGHBOURS * MAX_WINDOW;
    /** @brief The most blocks pump() gives before it reports a loop */
    static constexpr std::size_t PUMP_LIMIT = 10000;

    /**
     * @brief Joins the two links and makes both layers, not started
     * @param timing The times of both layers
     * @param window The window of both layers, 1 to MAX_WINDOW
     */
    explicit LinkLayerPair(LinkTiming timing = UDP_TIMING,
                           std::size_t window = MAX_IN_FLIGHT_PER_NEIGHBOUR)
        : timing(timing),
          window(window)
    {
        MemoryLink::Connect(linkA, linkB);
        EXPECT_EQ(linkA.start(inboxA), AbsLink::StartResult::OK);
        EXPECT_EQ(linkB.start(inboxB), AbsLink::StartResult::OK);
        makeA(A_START);
        makeB(B_START);
    }

    /**
     * @brief Makes A again, with nothing known, not started
     * @param start The start number of A
     * @param neighbours The places of its neighbour table, at most NEIGHBOURS
     */
    void makeA(std::uint32_t start, std::size_t neighbours = NEIGHBOURS)
    {
        listenerA.clear();
        madeA.emplace(A_INDEX,
                      linkA,
                      timing,
                      window,
                      start,
                      LinkLayerStorage{.neighbours = std::span(neighboursA).first(neighbours),
                                       .inFlight = inFlightA});
    }

    /**
     * @brief Makes B again, with nothing known, not started
     * @param start The start number of B
     * @param neighbours The places of its neighbour table, at most NEIGHBOURS
     */
    void makeB(std::uint32_t start, std::size_t neighbours = NEIGHBOURS)
    {
        listenerB.clear();
        madeB.emplace(B_INDEX,
                      linkB,
                      timing,
                      window,
                      start,
                      LinkLayerStorage{.neighbours = std::span(neighboursB).first(neighbours),
                                       .inFlight = inFlightB});
    }

    /**
     * @brief Get the link layer of A, as last made
     * @return The layer
     */
    LinkLayer &a()
    {
        if (!madeA.has_value())
        {
            std::abort(); // made by the constructor: never
        }
        return *madeA;
    }

    /**
     * @brief Get the link layer of B, as last made
     * @return The layer
     */
    LinkLayer &b()
    {
        if (!madeB.has_value())
        {
            std::abort(); // made by the constructor: never
        }
        return *madeB;
    }

    /**
     * @brief Starts A, and B if asked, then pumps: with both, the handshake is done on return
     * @param now The time
     * @param startB Whether to start B too, before A
     */
    void start(time::TimePoint<time::SystemClock> now, bool startB = true)
    {
        if (startB)
        {
            b().start(listenerB, now);
        }
        a().start(listenerA, now);
        pump(now);
    }

    /**
     * @brief Gives the oldest block queued for A to A
     * @param now The time
     * @return True when a block was given
     */
    bool deliverOneToA(time::TimePoint<time::SystemClock> now)
    {
        return inboxA.deliverOne([this, now](Neighbour from, std::span<const std::uint8_t> block) {
            a().onBlock(from, block, now);
        });
    }

    /**
     * @brief Gives the oldest block queued for B to B
     * @param now The time
     * @return True when a block was given
     */
    bool deliverOneToB(time::TimePoint<time::SystemClock> now)
    {
        return inboxB.deliverOne([this, now](Neighbour from, std::span<const std::uint8_t> block) {
            b().onBlock(from, block, now);
        });
    }

    /**
     * @brief Gives the blocks queued to their layers, in turn, until none is left
     * @param now The time
     */
    void pump(time::TimePoint<time::SystemClock> now)
    {
        for (std::size_t given = 0; given < PUMP_LIMIT; ++given)
        {
            const bool toA = deliverOneToA(now);
            const bool toB = deliverOneToB(now);
            if (!toA && !toB)
            {
                return;
            }
        }
        ADD_FAILURE() << "pump: the layers never stop sending to each other";
    }

    /**
     * @brief Runs process() on both layers, then pumps
     * @param now The time
     */
    void process(time::TimePoint<time::SystemClock> now)
    {
        static_cast<void>(a().process(now));
        static_cast<void>(b().process(now));
        pump(now);
    }

    LinkTiming timing;                                    ///< The times of both layers
    std::size_t window;                                   ///< The window of both layers
    MemoryLink linkA{A_ADDRESS};                          ///< The link of A
    MemoryLink linkB{B_ADDRESS};                          ///< The link of B
    BlockInbox inboxA;                                    ///< The blocks for A
    BlockInbox inboxB;                                    ///< The blocks for B
    RecordingLinkLayerListener listenerA;                 ///< What A told
    RecordingLinkLayerListener listenerB;                 ///< What B told
    std::array<NeighbourEntry, NEIGHBOURS> neighboursA{}; ///< The neighbour table of A
    std::array<NeighbourEntry, NEIGHBOURS> neighboursB{}; ///< The neighbour table of B
    std::array<InFlightFrame, IN_FLIGHT> inFlightA{};     ///< The window of A
    std::array<InFlightFrame, IN_FLIGHT> inFlightB{};     ///< The window of B
    std::optional<LinkLayer> madeA;                       ///< The link layer of A, through a()
    std::optional<LinkLayer> madeB;                       ///< The link layer of B, through b()
};

} // namespace quadrille::datalink
