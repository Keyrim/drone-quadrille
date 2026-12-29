#pragma once

#include "act_os/clock.hpp"
#include "act_os/critical_section.hpp"
#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/models/bulk_ack.hpp"
#include "datalink/models/bulk_block.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/models/bulk_counters.hpp"
#include "datalink/models/bulk_header.hpp"
#include "datalink/models/bulk_slot.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/route.hpp"
#include "datalink/models/service_link.hpp"
#include "datalink/services/abs_bulk_listener.hpp"
#include "datalink/services/abs_datalink_service.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <type_traits>

namespace quadrille::datalink
{

class AbsBulkLink;
class AbsDatalinkServicePort;
class DatalinkManager;

/**
 * @brief The lane of a node for what is too heavy for messages: blocks of up to BULK_PAYLOAD_SIZE
 *        bytes, from any node to the backend, hop by hop
 *
 * Each hop keeps a block until the next one acknowledges it, and no longer: the board, short of
 * RAM, holds it for the time of the UART only, and the gateway for the time of the Wi-Fi. A node
 * fills a block with open() and seal(); the gateway, in the middle, passes on what it receives; the
 * backend gives each block once to the method of deliverTo(), as it comes: a block lost then sent
 * again comes after those that followed it.
 *
 * A lane with no slot free takes nothing: open() gives no place, and a block received is not
 * acknowledged, so that its sender keeps it. Each acknowledgement tells the room left, which its
 * sender does not pass. A relay short of places first lets go of the blocks it sent the longest ago
 * without waiting for their acknowledgement: the backend tells the few that never came as missing.
 * It does so only while acknowledgements come: once none came for BULK_LATE_ACK the link is cut,
 * and it keeps its blocks for its return.
 *
 * It is a service of its manager, whose thread does all the work, and it speaks to the links
 * itself: the blocks go beside those of the link layer, to the neighbour the table of the nodes
 * gives for the backend.
 *
 * @note open() and seal() take no lock and never wait: a slot goes from a thread to another by its
 *       state, an atomic.
 * @note Logs nothing: what it drops, it counts.
 * @note Made at start-up, once the manager is started, neither copied nor moved. Destroyed once the
 *       manager is stopped, and its links with it.
 */
class BulkLane final : public AbsDatalinkService
{
  public:
    /** @brief Calls the method of the owner given to deliverTo() */
    using Deliver = void (*)(void *owner, const BulkBlock &block);

  public:
    /**
     * @brief Constructor: links the lane in its manager, and listens to the links
     * @param manager The manager; must outlive the lane
     * @param links The bulk side of each link of the manager, in the order of its links, at most
     *              MAX_LINKS; nullptr for one that has none. Read here only; a link must outlive
     *              the lane.
     * @param storage The slots and the streams received, of a BulkBuffers; must outlive the lane
     * @param retry The wait before a block with no acknowledgement goes again: that of the link
     *              towards the backend
     */
    BulkLane(DatalinkManager &manager,
             std::span<AbsBulkLink *const> links,
             BulkStorage storage,
             act::os::Clock::duration retry);
    /** @brief Leave the links and the manager */
    ~BulkLane();

    BulkLane(const BulkLane &) = delete;
    BulkLane(BulkLane &&) = delete;
    BulkLane &operator=(const BulkLane &) = delete;
    BulkLane &operator=(BulkLane &&) = delete;

  public:
    /**
     * @brief Open a block to fill, for the backend
     * @note From any thread or an interrupt that may call the OS, by one caller at a time, which
     *       opens the next block once it sealed this one.
     * @return The place of its payload, BULK_PAYLOAD_SIZE bytes; empty when no slot is free
     */
    [[nodiscard]] std::span<std::uint8_t> open();
    /**
     * @brief Send the block opened, and wake the thread of datalink
     * @note As open(). Nothing when no block is open.
     * @param size The bytes filled; 0 gives the slot back, and sends nothing
     */
    void seal(std::size_t size);

    /**
     * @brief Give the blocks received to a method of an owner, on the backend
     * @note Until then the lane takes no block, as with no slot free: none is acknowledged, and its
     *       sender keeps it.
     * @tparam Method `void (Owner::*)(const BulkBlock &block)`: called in the thread of datalink,
     *                with no lock of datalink held
     * @param owner The object whose method is called; must outlive the lane
     */
    template <auto Method>
    void deliverTo(auto &owner)
    {
        using Owner = std::remove_reference_t<decltype(owner)>;
        m_owner = &owner;
        m_deliver.store(
            [](void *target, const BulkBlock &block) {
                (static_cast<Owner *>(target)->*Method)(block);
            },
            std::memory_order_release);
    }

    /**
     * @brief Get what the lane counted
     * @return The counts, from any thread; each is read on its own
     */
    [[nodiscard]] BulkCounters counters() const;
    /**
     * @brief Get how many blocks the lane holds, being filled or waiting for their acknowledgement
     * @return The slots taken, from any thread
     */
    [[nodiscard]] std::size_t held() const;
    /** @brief Get how many blocks the lane holds at most @return The slots given at construction */
    [[nodiscard]] std::size_t capacity() const;

    // AbsDatalinkService: in the thread of datalink, the lock held.
    /** @brief Takes none: the lane has no message @return false */
    [[nodiscard]] bool onMessage(NodeId source,
                                 std::uint32_t messageId,
                                 std::span<const std::uint8_t> payload,
                                 act::os::Clock::time_point now) override;
    /** @brief Nothing: each turn reads the route */
    void onNodeAppeared(NodeId node, NodeType type) override;
    /** @brief Nothing: each turn reads the route */
    void onNodeLost(NodeId node, NodeType type) override;
    /** @brief Nothing: a stream is replaced by a newer one when its place is needed */
    void onNodeForgotten(NodeId node) override;
    /** @brief Take the acknowledgements and the blocks that came, acknowledge, and send; the lock
     *         released but to read the route */
    void process(act::os::Clock::time_point now) override;

  private:
    /** @brief The acknowledgements that wait for the thread; one more is dropped, the next one
     *         telling all it told */
    static constexpr std::size_t MAX_WAITING_ACKS = 8;

    /** @brief The ear of the lane on one link: adds the index of the link */
    class Ear final : public AbsBulkListener
    {
      public:
        /** @brief Bind the ear @param lane Its lane @param link The index of its link */
        void bind(BulkLane &lane, std::uint8_t link);
        [[nodiscard]] std::span<std::uint8_t> onBulkHeader(
            Neighbour from, std::span<const std::uint8_t> header) override;
        void onBulkPayload() override;
        void onBulkAck(Neighbour from, std::span<const std::uint8_t> ack) override;

      private:
        BulkLane *m_lane{nullptr};
        std::uint8_t m_link{0};
        BulkSlot *m_filling{nullptr}; ///< The slot of the header given last, its payload to come
    };

    /** @brief The counts, each written by any thread */
    struct Counts
    {
        std::atomic<std::uint32_t> sent{0};
        std::atomic<std::uint32_t> resent{0};
        std::atomic<std::uint32_t> received{0};
        std::atomic<std::uint32_t> duplicates{0};
        std::atomic<std::uint32_t> droppedCrc{0};
        std::atomic<std::uint32_t> noPlace{0};
        std::atomic<std::uint32_t> letGo{0};
        std::atomic<std::uint32_t> missing{0};
    };

    /** @brief Tell whether a block received has somewhere to go: the next hop or, on the backend,
     *         the owner of deliverTo(); from any thread */
    [[nodiscard]] bool isTaking() const;
    /** @brief Take a free slot, to fill it; nullptr when there is none; from any thread */
    [[nodiscard]] BulkSlot *takeFreeSlot();
    /** @brief Give a slot filled to the thread, and wake it; from any thread */
    void handOver(BulkSlot &slot);
    /** @brief Have the thread make a turn that works; from any thread */
    void wake();

    // The work of a turn, in the thread, the lock released.
    /** @brief The turn */
    void work();
    /** @brief Take the acknowledgements that wait */
    void takeAcks();
    /** @brief Free the blocks an acknowledgement tells, and mark those it shows lost */
    void apply(const BulkAck &ack);
    /** @brief Take each slot ready, in the order they were filled */
    void takeReady();
    /** @brief Number a block filled here, and write its header but what each send writes */
    void number(BulkSlot &slot);
    /** @brief Take a block received, or drop it when it is damaged */
    void receive(BulkSlot &slot);
    /** @brief Take a block received intact: drop it when it came already, deliver it, or keep it to
     *         pass it on */
    void take(const BulkHeader &header, BulkSlot &slot);
    /** @brief Give a block to the owner of deliverTo() */
    void deliver(const BulkHeader &header, std::uint32_t missing, const BulkSlot &slot);
    /** @brief Find the stream of a start of a node, or open it in the place unused the longest;
     *         nullptr when the lane receives nothing */
    [[nodiscard]] BulkReceiveStream *streamOf(const BulkHeader &header);
    /** @brief Free the blocks relayed that were sent the longest ago, when few places are free and
     *         the next hop still acknowledges: they most likely came, and a block refused is lost
     *         at its origin */
    void letGo();
    /** @brief Send the acknowledgements due */
    void sendAcks();
    /** @brief Send what is to send, as far as the room of the next hop goes; a block past the
     *         window of its start waits, and holds no other back */
    void forward();
    /** @brief Mark every block sent as to send again: its next hop changed, or is gone */
    void sendAllAgain();
    /** @brief Find the number of the oldest block of the start of a slot that may still come: held
     *         here, or by the hop before; it tells the next hop what never will */
    [[nodiscard]] std::uint32_t oldestOf(const BulkSlot &slot) const;
    /** @brief Send a block to the next hop, `behind` numbers after the oldest of its start
     *         @return Whether the link took it */
    [[nodiscard]] bool send(BulkSlot &slot, std::uint32_t behind, bool ackWanted);
    /** @brief Find the slot in a state filled first, of those filled after another one when it is
     *         given; nullptr when there is none */
    [[nodiscard]] BulkSlot *firstIn(BulkSlotState state, const BulkSlot *after = nullptr);
    /** @brief Count the slots in a state */
    [[nodiscard]] std::size_t countIn(BulkSlotState state) const;
    /** @brief Tell whether two blocks are of the same start of the same node */
    [[nodiscard]] static bool IsSameStart(const BulkSlot &one, const BulkSlot &other);

  private:
    DatalinkManager &m_manager;
    AbsDatalinkServicePort &m_port;
    const NodeIdentity m_self;
    const act::os::Clock::duration m_retry;
    std::array<AbsBulkLink *, MAX_LINKS> m_links{};
    std::array<Ear, MAX_LINKS> m_ears{};
    const std::span<BulkSlot> m_slots;
    const std::span<BulkReceiveStream> m_receives; ///< Of the thread
    ServiceLink m_serviceLink;

    // Of any thread
    std::atomic<bool> m_touched{false};         ///< Something came since the last turn that works
    std::atomic<std::uint32_t> m_nextTicket{0}; ///< The order the slots are filled in
    std::array<std::atomic<bool>, MAX_LINKS> m_refused{}; ///< A block came with no place, per link
    std::atomic<Deliver> m_deliver{nullptr};
    void *m_owner{nullptr}; ///< Written before m_deliver
    Counts m_counts;
    act::os::CriticalSection m_acksGuard;
    std::array<BulkAck, MAX_WAITING_ACKS> m_acks{}; ///< Guarded by m_acksGuard
    std::size_t m_ackCount{0};                      ///< Guarded by m_acksGuard

    BulkSlot *m_open{nullptr}; ///< Of the caller of open() and seal()

    // Of the thread
    act::os::Clock::time_point m_now;  ///< The time of the turn
    std::optional<Route> m_route;      ///< Towards the backend, read at each turn
    std::optional<Route> m_sentBy;     ///< The route of the blocks sent
    std::uint32_t m_nextSequence{0};   ///< The number of the next block filled here
    std::uint32_t m_nextSendNumber{0}; ///< The order the blocks are sent in
    std::size_t m_room;                ///< The blocks the next hop has a place for
    std::size_t m_sentSinceAckWanted{
        0}; ///< The blocks sent since one asked for its acknowledgement
    act::os::Clock::time_point m_lastSend;               ///< When a block was last sent
    std::optional<act::os::Clock::time_point> m_ackedAt; ///< When an acknowledgement last came
    bool m_hasWorkLeft{false};                           ///< The next turn works, whatever comes
};

} // namespace quadrille::datalink
