# Datalink, a reliable delivery to any node: the plan <!-- omit from toc -->

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development
> (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use
> checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the ground delivery of `datalink`, which serves the `backend` only and which
`DatalinkManager` runs itself, by a reliable delivery towards any node, made of services that
components hold as members, so that the manager tests no node type.

**Architecture:** `DatalinkManager` gains a generic hook, `AbsDatalinkService`, and implements a
port, `AbsDatalinkServicePort`, for the services above the node layer. `ReliableSenderBase` and
its three senders (`ReliableSender<T>` by node, `OneOfTypeSender<T>`, `EachOfTypeSender<T>`) and
`ReliableReceiver` are such services, built on today's `GroundStream` and
`GroundReceiveStreams`, renamed and given a target. The ground classes, and the ground code of
the manager, then go.

**Tech Stack:** C++20, CMake presets `linux`, `stm32f405`, `esp32c3`; nanopb; FreeRTOS on the
STM32, the FreeRTOS of ESP-IDF; GoogleTest.

**Spec:**
[2026-12-09-datalink-reliable-delivery-design.md](../specs/2026-12-09-datalink-reliable-delivery-design.md).
Read it first, then [datalink](../../architecture/components/datalink.md): this plan argues from
both and does not repeat their why.

## Table of contents <!-- omit from toc -->

- [Global Constraints](#global-constraints)
- [Review Focus](#review-focus)
- [File map](#file-map)
- [Task 1: rename the ground delivery to the reliable delivery](#task-1-rename-the-ground-delivery-to-the-reliable-delivery)
- [Task 2: the room towards a node](#task-2-the-room-towards-a-node)
- [Task 3: the service hook of the manager](#task-3-the-service-hook-of-the-manager)
- [Task 4: a stream with a target](#task-4-a-stream-with-a-target)
- [Task 5: the reliable receiver](#task-5-the-reliable-receiver)
- [Task 6: the reliable sender, by node](#task-6-the-reliable-sender-by-node)
- [Task 7: the senders bound to a node type](#task-7-the-senders-bound-to-a-node-type)
- [Task 8: the logs, the scenario and the programs on the new classes](#task-8-the-logs-the-scenario-and-the-programs-on-the-new-classes)
- [Task 9: remove the ground delivery](#task-9-remove-the-ground-delivery)
- [Task 10: the boards](#task-10-the-boards)
- [Task 11: the docs](#task-11-the-docs)

## Global Constraints

- Everything written is in English: code, comments, docs, commits (R-1).
- Commits follow Conventional Commits (CONTRIB-1) and end with
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- [cpp.md](../../../rules/coding-rules/cpp.md) applies whole. Above all: no RTTI on a board
  (CPP-6), no allocation once started (CPP-7), one class per file (CPP-17), Doxygen on every
  header, a failure returned as an enum starting at `OK` and `[[nodiscard]]` (CPP-15), an
  interface holds no state (CPP-16), at most one stateful base class.
- Namespace `quadrille::datalink`. `SysTime` here means `time::TimePoint<time::SystemClock>`.
- Values, unchanged, renamed: `RELIABLE_RETRY` 1 s, `RELIABLE_ACK_PERIOD` 50 ms,
  `RELIABLE_WINDOW` 64, `RELIABLE_PAYLOAD_SIZE` 192. Ids: 2 `datalink.ReliableRecord`,
  3 `datalink.ReliableAck`, same fields as `GroundRecord` and `GroundAck`. `PROTOCOL_VERSION`
  stays 1.
- After Task 9, `cpp/lib/datalink/src/services/datalink_manager.cpp` names no `NodeType::` value,
  and neither do `reliable_sender_base.*`, `reliable_receiver.*`, `reliable_stream.*`,
  `reliable_receive_streams.*`.
- A component method is never called with the lock of `datalink` held; a service calls one only
  through `AbsDatalinkServicePort::callUnlocked()`.
- Verification of each task, in the devcontainer: `scripts/build.sh linux`, then
  `ctest --preset linux` from `cpp/` (all pass), then `scripts/lint-cpp.sh`,
  `scripts/lint-markdown.sh`, `scripts/lint-message-ids.sh` (all clean). Tasks 8 to 10 also build
  `stm32f405` and `esp32c3`.

## Review Focus

1. A log of `datalink`, written while a service runs, goes back into a `OneOfTypeSender` of the
   same manager: nothing deadlocks. Test in Task 7.
2. A `ReliableRecord` or `ReliableAck` that does not decode, or of a type no service takes:
   counted, nothing crashes, nothing is acknowledged. Tests in Tasks 3 and 5.
3. A target that restarts with the same identity (new start number): every record held reaches
   it once. Test in Task 6.
4. `EachOfTypeSender` when a node of its type appears and every stream is taken: refused,
   counted, the other streams go on. Test in Task 7.
5. A `ReliableReceiver` whose streams are all taken by senders still in the table: the record of
   a new sender is dropped, counted, and delivered once a sender is forgotten. Test in Task 5.

## File map

All under `cpp/lib/datalink/` unless stated.

| File | Responsibility | Task |
| --- | --- | --- |
| `proto/datalink.proto`, `.options`, `cpp/config/message-ids.txt` | `ReliableRecord`, `ReliableAck` | 1 |
| `include/datalink/constants/datalink_constants.hpp` | `RELIABLE_*` | 1 |
| `include/datalink/models/reliable_record_slot.hpp`, `reliable_counters.hpp`, `reliable_receive_state.hpp`, `reliable_record_view.hpp` | renamed ground models | 1 |
| `services/reliable_stream.*` (was `ground_stream.*`) | the records of one destination | 1, 4 |
| `services/reliable_receive_streams.*` (was `ground_receive_streams.*`) | the streams received of one type | 1 |
| `services/node_layer.*` | `hasRoomTowards(NodeId)` | 2 |
| `include/datalink/models/service_claim.hpp`, `service_link.hpp` | what a service claims, its place in the list | 3 |
| `include/datalink/services/abs_datalink_service.hpp`, `abs_datalink_service_port.hpp` | the hook and the port | 3 |
| `services/datalink_manager.*` | links, calls and serves the services | 3, 9 |
| `include/datalink/types/take_result.hpp` | `TakeResult`, moved from `ground_watch.hpp` | 5 |
| `services/reliable_receiver.*`, `models/reliable_receiver_buffers.hpp` | the receiver | 5 |
| `services/reliable_sender_base.*`, `services/reliable_sender.hpp`, `models/reliable_sender_buffers.hpp`, `models/reliable_sender_storage.hpp`, `utilities/reliable_encoding.hpp` | the sender by node | 6 |
| `services/one_of_type_sender.hpp`, `services/each_of_type_sender.hpp`, `models/each_send_outcome.hpp` | the senders bound to a type | 7 |
| `cpp/lib/diag/.../ground_log_sink.*`, `log_receiver.*` | the logs on the new classes | 8 |
| `tests/test_reliable_*.cpp`, `tests/multi_drone_fixture.hpp`, `tests/board_scenario.hpp` | tests | 3 to 8 |
| `cpp/app/backend/main.cpp`, `cpp/app/flight-controller/sim/main.cpp`, the board checks | programs | 8, 10 |
| `docs/...` | docs | 11 |

## Task 1: rename the ground delivery to the reliable delivery

No behaviour changes: names only, so that the next tasks build on the final names.

**Files:**

- Modify: `proto/datalink.proto`, `proto/datalink.options`, `cpp/config/message-ids.txt`,
  `include/datalink/constants/datalink_constants.hpp`, every file that names what is renamed.
- Rename (`git mv`): `ground_record_slot.hpp` to `reliable_record_slot.hpp`,
  `ground_counters.hpp` to `reliable_counters.hpp`, `ground_receive_state.hpp` to
  `reliable_receive_state.hpp`, `ground_record_view.hpp` to `reliable_record_view.hpp`,
  `ground_stream.*` to `reliable_stream.*`, `ground_receive_streams.*` to
  `reliable_receive_streams.*`, `tests/test_ground_stream.cpp` to `tests/test_reliable_stream.cpp`,
  `tests/test_ground_receive_streams.cpp` to `tests/test_reliable_receive_streams.cpp`.

**Interfaces:**

- Produces: `ReliableRecordSlot`, `ReliableCounters`, `ReliableReceiveState`,
  `ReliableRecordView`, `ReliableStream` (was `GroundStream`, same API, `onBackendAppeared()`
  renamed `onTargetAppeared()`), `ReliableReceiveStreams` (was `GroundReceiveStreams`, same
  API), `RELIABLE_RECORD_ID`, `RELIABLE_ACK_ID`, `RELIABLE_RETRY`, `RELIABLE_ACK_PERIOD`,
  `RELIABLE_WINDOW`, `RELIABLE_PAYLOAD_SIZE`, nanopb `datalink_ReliableRecord`,
  `datalink_ReliableAck`. `GroundSender`, `GroundSenderBase`, `GroundWatch`, `watchGround()`
  keep their names until Task 9; `DatalinkCounters::ground` keeps its name, of type
  `ReliableCounters`.

- [ ] **Step 1: Rename, with `git mv` for the files, then the identifiers**
- [ ] **Step 2: Build `linux` and run every test: all pass, with the same count as before**

Run: `scripts/build.sh linux && (cd cpp && ctest --preset linux)`.

- [ ] **Step 3: Run the three lint scripts: clean**
- [ ] **Step 4: Commit** `refactor(datalink): name the ground delivery the reliable delivery`

## Task 2: the room towards a node

**Files:**

- Modify: `include/datalink/services/node_layer.hpp`, `src/services/node_layer.cpp`
- Test: `tests/test_node_layer.cpp`

**Interfaces:**

- Produces: `[[nodiscard]] bool NodeLayer::hasRoomTowards(NodeId node) const`: true when the node
  is in the table, not lost, and the link layer of its route has room towards the neighbour of
  the route.

- [ ] **Step 1: Write the failing tests** in `test_node_layer.cpp`, on the rig the other tests of
  the file use: `HasRoomTowardsANodeHeard` (true once the node is heard), `HasNoRoomTowardsANodeUnknownOrLost`
  (false for an id never heard, false once it is lost), `HasNoRoomTowardsANodeWhoseWindowIsFull`
  (false after `MAX_IN_FLIGHT_PER_NEIGHBOUR` `ACKED` sends not acknowledged).
- [ ] **Step 2: Run them: they fail to compile**
- [ ] **Step 3: Implement it**, from the route of `NodeTable::find(node)` and
  `LinkLayer::hasRoom()`
- [ ] **Step 4: Run every test: pass**
- [ ] **Step 5: Commit** `feat(datalink): tell the room towards a node`

## Task 3: the service hook of the manager

The manager offers its messages, its node events and a turn to linked services, and serves them
through a port. The ground code of the manager still runs, for the messages no service takes.

**Files:**

- Create: `include/datalink/models/service_claim.hpp`, `include/datalink/models/service_link.hpp`,
  `include/datalink/services/abs_datalink_service.hpp`,
  `include/datalink/services/abs_datalink_service_port.hpp`
- Modify: `datalink_manager.hpp`, `datalink_manager.cpp`, `models/datalink_counters.hpp`
- Test: `tests/test_datalink_services.cpp` (new), `tests/recording_service.hpp` (new test
  double), `CMakeLists.txt`

**Interfaces:**

- Produces:

```cpp
enum class ServiceKind : std::uint8_t { RELIABLE_SENDER, RELIABLE_RECEIVER };
struct ServiceClaim   // compared with = default operator==
{ ServiceKind kind; std::uint32_t messageId; };
struct ServiceLink { AbsDatalinkService *service{}; ServiceClaim claim{}; ServiceLink *next{}; };

// Interface, protected non-virtual destructor; every call in the thread, lock held
class AbsDatalinkService
{
  public:
    [[nodiscard]] virtual bool onMessage(NodeId source, std::uint32_t messageId,
                                         std::span<const std::uint8_t> payload, SysTime now) = 0;
    virtual void onNodeAppeared(NodeId node, NodeType type) = 0;
    virtual void onNodeLost(NodeId node, NodeType type) = 0;
    virtual void onNodeForgotten(NodeId node) = 0;
    virtual void process(SysTime now) = 0;
};

class AbsDatalinkServicePort   // interface, implemented by DatalinkManager
{
  public:
    // In the thread of datalink, from a method of AbsDatalinkService:
    [[nodiscard]] virtual NodeLayer::SendResult sendFromService(
        const Destination &destination, std::uint32_t messageId, Delivery delivery,
        std::span<const std::uint8_t> payload, SysTime now) = 0;
    [[nodiscard]] virtual bool hasRoomTowards(NodeId node) const = 0;
    [[nodiscard]] virtual bool isHeard(NodeId node) const = 0;     // in the table, not lost
    using CallOut = void (*)(void *context);
    virtual void callUnlocked(void *context, CallOut call) = 0;    // lock released around the call
    virtual void countMalformed() = 0;   // NodeLayerCounters::malformed + 1
    // In any thread but an interrupt, lock not held by the caller:
    [[nodiscard]] virtual bool isKnown(NodeId node) const = 0;     // in the table, lost or not
    using NodeVisitor = void (*)(void *context, NodeId node, bool lost);
    virtual void forEachNodeOf(NodeType type, void *context, NodeVisitor visit) const = 0;
    virtual void runLocked(void *context, CallOut call) = 0;       // lock, call, unlock, wake the thread
};

// DatalinkManager additionally inherits AbsDatalinkServicePort, and:
// CLAIMED: logged as an error, never called
enum class LinkServiceResult : std::uint8_t { OK, CLAIMED };
[[nodiscard]] LinkServiceResult linkService(ServiceLink &link);   // from any thread, at start-up
void unlinkService(ServiceLink &link);
// DatalinkCounters gains: std::uint32_t notTaken; ///< datalink messages no service took
```

`isKnown()` and `forEachNodeOf()` take the lock themselves; inside a service method, the lock
is held, so the port gives a service the same calls without locking again: the builder makes
that split (a second, thread-only pair, or a flag of the thread), as long as both work.

- [ ] **Step 1: Write the failing tests** in `test_datalink_services.cpp`, on `DatalinkFixture`,
  with `RecordingService`, a test double that implements `AbsDatalinkService`, links itself with
  a claim `{RELIABLE_SENDER, 4}`, takes the messages of id 4 and records every call:
  - `AServiceGetsTheMessagesOfItsReservedId`: the drone's service sends id 4 to the ground through
    `sendFromService` in its `process()`; the ground's service records one `onMessage` from
    `DRONE_ID`.
  - `AMessageNoServiceTakesIsCounted`: an id 4 message to a ground with no service:
    `counters().notTaken == 1`.
  - `AServiceIsToldTheNodesThatAppearAreLostAndForgotten`: records `onNodeAppeared(GROUND_ID,
    BACKEND)`, then `onNodeLost` after the link is down `LOST_AFTER`.
  - `ASecondServiceOfTheSameClaimIsRefused`: `linkService()` answers `CLAIMED`, and it is never
    called.
  - `AServiceCallsTheManagerWithTheLockReleased`: inside `callUnlocked()`, the service calls
    `manager.send()` of a `TestAcked`; nothing deadlocks, and the ground gets it.
  - `RunLockedWakesTheThread`: `runLocked()` from the test thread makes the next turn call
    `process()`.
  - `AServiceProcessesOncePerTurn`, after the messages sent are given to the node layer.
- [ ] **Step 2: Run them: they fail to compile**
- [ ] **Step 3: Implement the hook and the port in the manager.** Reserved ids offered to the
  services: from 2 to `FIRST_COMPONENT_MESSAGE_ID - 1`, in the order of linking, until one takes
  it; `RELIABLE_RECORD_ID` and `RELIABLE_ACK_ID` that no service takes go to today's ground code,
  until Task 9. `process()` of every service runs right after `runGroundSenders()`. Node events
  go to the services after the node watches.
- [ ] **Step 4: Run every test: pass**
- [ ] **Step 5: Commit** `feat(datalink): offer the manager to services above the node layer`

## Task 4: a stream with a target

**Files:**

- Modify: `include/datalink/services/reliable_stream.hpp`, `src/services/reliable_stream.cpp`
- Test: `tests/test_reliable_stream.cpp`

**Interfaces:**

- Consumes: `ReliableStream` of Task 1.
- Produces, on `ReliableStream`, besides its API of Task 1:

```cpp
ReliableStream() = default;   // unbound, closed
void bind(std::uint32_t messageId, std::uint32_t ownStart, std::span<ReliableRecordSlot> slots);
void open(std::optional<NodeId> target, std::uint32_t firstNumber);   // empty, numbered from firstNumber
[[nodiscard]] bool isOpen() const;
[[nodiscard]] std::optional<NodeId> target() const;
void retarget(std::optional<NodeId> target);   // keeps its records; every record held due at once
[[nodiscard]] std::uint32_t close();           // frees every record, closes; returns how many it held
[[nodiscard]] std::uint32_t nextNumber() const;
```

  `process(now, bool targetHeard, trySend)` keeps the behaviour of `process(now, backendHeard,
  trySend)`; a closed stream refuses `push()` with `FULL` and offers nothing.

- [ ] **Step 1: Write the failing tests**: `OpenNumbersFromTheFirstNumberGiven` (open at 41: the
  first record offered is 41, `oldestHeld` 41); `RetargetMakesEveryRecordHeldDue` (records sent,
  not acknowledged: after `retarget`, all offered again at once, before `RELIABLE_RETRY`);
  `CloseFreesEveryRecordAndCountsThem` (3 held: `close() == 3`, then `push` answers `FULL`);
  `ReopenedTheStreamStartsAtTheNumberGiven` (close, open at `nextNumber()`: numbers go on). The
  tests of Task 1 call `bind` then `open(std::nullopt, 1)`.
- [ ] **Step 2: Run them: they fail**
- [ ] **Step 3: Implement**
- [ ] **Step 4: Run every test: pass**
- [ ] **Step 5: Commit** `feat(datalink): give a reliable stream a target`

## Task 5: the reliable receiver

**Files:**

- Create: `include/datalink/types/take_result.hpp` (moved out of `ground_watch.hpp`, which
  includes it until Task 9), `include/datalink/services/reliable_receiver.hpp`,
  `src/services/reliable_receiver.cpp`, `include/datalink/models/reliable_receiver_buffers.hpp`
- Modify: `datalink_manager.hpp` (`receiveReliable`)
- Test: `tests/test_reliable_receiver.cpp`

**Interfaces:**

- Consumes: Task 3 (`AbsDatalinkService`, `ServiceLink`, the port), `ReliableReceiveStreams`.
- Produces:

```cpp
// One stream per sender node that may send
template <std::size_t STREAMS> class ReliableReceiverBuffers
{ public: [[nodiscard]] std::span<ReliableReceiveState> streams(); };

// Made by the manager only; not copied nor moved
class ReliableReceiver final : public AbsDatalinkService
{
  public:
    ~ReliableReceiver();                                   // unlinks
    [[nodiscard]] ReliableCounters counters() const;       // droppedTooFar, receiversFull
};

// DatalinkManager:
// Method: TakeResult (Owner::*)(NodeId source, const TMessage &message)
template <class TMessage, auto Method>
[[nodiscard]] ReliableReceiver receiveReliable(auto &owner, std::span<ReliableReceiveState> streams);
```

  It takes `RELIABLE_RECORD_ID` whose `message_id` is its own, decodes the message, calls the
  method through `callUnlocked`, marks it taken unless `NO_ROOM`; a payload that does not
  decode is counted in `NodeLayerCounters::malformed` (through the port) and taken. Its
  `process()` sends each ack due as `datalink_ReliableAck` to `ToNode(source)`, `ACKED`. Its
  `onNodeForgotten()` calls `ReliableReceiveStreams::forget()`. It claims
  `{RELIABLE_RECEIVER, msgid}`.

- [ ] **Step 1: Write the failing tests**, on `DatalinkFixture`, the drone side driven by today's
  `GroundSender<TestGround>` (its records are `ReliableRecord` since Task 1, sent to the
  backend):
  - `AReliableRecordReachesTheMethodOnce`: values 1..5 sent, the method of the ground gets each
    once, `sources == DRONE_ID`.
  - `ARecordRefusedForNoRoomComesBack`: the method answers `NO_ROOM` once; the value is given
    again after `RELIABLE_RETRY`, then taken; delivered once in total.
  - `ARecordThatDoesNotDecodeIsCountedAndTaken`: a `ReliableRecord` injected with a payload that
    is not a `TestGround` (as `groundRecordOf(..., BAD)` does): `malformed` + 1, method not
    called, acknowledged.
  - `ARecordOfAnotherTypeIsNotTaken`: a receiver of `TestLog` only; a `TestGround` record:
    `notTaken` + 1.
  - `ASecondReceiverOfATypeIsRefused`.
  - `AReceiverWithNoFreeStreamDropsTheNewSenderUntilOneIsForgotten` (Review Focus 5):
    `ReliableReceiverBuffers<1>`, two senders: the second's records counted in `receiversFull`,
    delivered once the first is forgotten.
- [ ] **Step 2: Run them: they fail to compile**
- [ ] **Step 3: Implement**
- [ ] **Step 4: Run every test: pass**
- [ ] **Step 5: Commit** `feat(datalink): receive a reliable delivery on any node`

## Task 6: the reliable sender, by node

**Files:**

- Create: `include/datalink/utilities/reliable_encoding.hpp`,
  `include/datalink/models/reliable_sender_storage.hpp`,
  `include/datalink/models/reliable_sender_buffers.hpp`,
  `include/datalink/services/reliable_sender_base.hpp`, `src/services/reliable_sender_base.cpp`,
  `include/datalink/services/reliable_sender.hpp`
- Modify: `models/reliable_counters.hpp`
- Test: `tests/test_reliable_sender.cpp`, `CMakeLists.txt`

**Interfaces:**

- Consumes: Tasks 2 to 5.
- Produces:

```cpp
enum class ReliableSendResult : std::uint8_t
{ OK, TOO_LARGE, UNKNOWN_NODE, NO_STREAM, FULL, NOT_LINKED };   // NOT_LINKED: a second sender

struct ReliableSenderStorage
{ std::span<ReliableStream> streams; std::span<ReliableRecordSlot> slots; };
template <std::size_t STREAMS, std::size_t SLOTS> class ReliableSenderBuffers   // SLOTS per stream
{ public: [[nodiscard]] ReliableSenderStorage storage(); };

template <class TMessage>   // free function: encodes into the slot size, or nullopt when too large
[[nodiscard]] std::optional<std::size_t> encodeReliable(
    const TMessage &message, std::span<std::uint8_t, RELIABLE_PAYLOAD_SIZE> out);

class ReliableSenderBase : public AbsDatalinkService   // not copied nor moved
{
  public:
    [[nodiscard]] ReliableCounters counters() const;
  protected:
    ReliableSenderBase(DatalinkManager &manager, std::uint32_t messageId, ReliableSenderStorage storage);
    ~ReliableSenderBase();
    // Any thread, under the lock it takes, then wakes the thread:
    [[nodiscard]] ReliableSendResult pushTo(NodeId destination, std::span<const std::uint8_t> payload);
    // Thread only, lock held: for the senders bound to a type
    [[nodiscard]] ReliableStream *streamOf(NodeId target);
    [[nodiscard]] ReliableStream *openStream(std::optional<NodeId> target);   // nullptr: none free
    [[nodiscard]] ReliableSendResult pushInto(ReliableStream &stream,
                                              std::span<const std::uint8_t> payload);
    virtual void onTargetForgotten(ReliableStream &stream);   // default: close, count droppedForgotten
    AbsDatalinkServicePort &port();
    // AbsDatalinkService, overridable, each override calls the base:
    bool onMessage(...) override;   void onNodeAppeared(...) override;   void onNodeLost(...) override;
    void onNodeForgotten(NodeId) override;   void process(SysTime) override;
};

template <class TMessage> class ReliableSender final : public ReliableSenderBase
{
  public:
    ReliableSender(DatalinkManager &manager, ReliableSenderStorage storage);
    [[nodiscard]] ReliableSendResult send(NodeId destination, const TMessage &message);
};
// ReliableCounters gains: droppedForgotten, refusedUnknownNode, refusedNoStream (refusedFull exists).
```

  Behaviour, from the spec, [The reliable sender](../specs/2026-12-09-datalink-reliable-delivery-design.md#the-reliable-sender):
  a new stream opens at the sender's high-water number (the greatest `nextNumber()` any of its
  streams reached in this run); `process()` offers each open stream with a target heard, into
  `hasRoomTowards(target)`, as `ReliableRecord` to `ToNode(target)`, `ACKED`; an ack from a node
  goes to the stream whose target it is; `onNodeAppeared` of a target calls
  `onTargetAppeared()`; `onNodeForgotten` of a target calls `onTargetForgotten()`. It claims
  `{RELIABLE_SENDER, msgid}`.

- [ ] **Step 1: Write the failing tests**, on `DatalinkFixture`, the ground with a
  `ReliableReceiver` of `TestGround` (Task 5):
  - `TheBackendSendsToADroneByItsIdentity`: the ground holds a `ReliableSender<TestGround>` and
    sends 1..10 to `DRONE_ID`; the drone's receiver gets each once.
  - `ALinkDownForAFewSecondsLosesNoRecordTowardsADrone`: through the gateway, the hop gateway -
    ground down 2 s in the middle of 100 sends: every value once, `refusedFull == 0`.
  - `ASendToANodeNotInTheTableIsRefused`: `UNKNOWN_NODE`, `refusedUnknownNode == 1`.
  - `ASendToANodeLostButKnownIsKeptAndDeliveredWhenHeardAgain`.
  - `ASendToANewDestinationWithNoFreeStreamIsRefused`: `ReliableSenderBuffers<1, 4>`, a second
    destination: `NO_STREAM`.
  - `ATargetForgottenFreesItsStreamAndCountsItsRecords`.
  - `AStreamOpenedAgainForADestinationThatKeptItsOldStreamIsDelivered`: the ground forgets the
    drone (its table full of other nodes), the drone keeps the ground; sends after: every value
    delivered, none taken as a duplicate.
  - `ATargetRestartedWithTheSameIdentityGetsEveryRecordHeld` (Review Focus 3): the drone's node
    restarts with a new start number, records held reach it once.
  - `ASecondSenderOfATypeAnswersNotLinked`.
- [ ] **Step 2: Run them: they fail to compile**
- [ ] **Step 3: Implement**
- [ ] **Step 4: Run every test: pass**
- [ ] **Step 5: Commit** `feat(datalink): send a reliable delivery to a node`

## Task 7: the senders bound to a node type

**Files:**

- Create: `include/datalink/services/one_of_type_sender.hpp`,
  `include/datalink/services/each_of_type_sender.hpp`,
  `include/datalink/models/each_send_outcome.hpp`, `tests/multi_drone_fixture.hpp`
- Test: `tests/test_type_senders.cpp`

**Interfaces:**

- Consumes: `ReliableSenderBase`, `encodeReliable` (Task 6).
- Produces:

```cpp
template <class TMessage> class OneOfTypeSender final : public ReliableSenderBase   // storage: 1 stream
{
  public:
    OneOfTypeSender(DatalinkManager &manager, NodeType type, ReliableSenderStorage storage);
    [[nodiscard]] ReliableSendResult send(const TMessage &message);   // OK, TOO_LARGE, FULL, NOT_LINKED
};

struct EachSendOutcome { ReliableSendResult result; std::uint32_t taken; std::uint32_t refused; };
template <class TMessage> class EachOfTypeSender final : public ReliableSenderBase
{
  public:
    EachOfTypeSender(DatalinkManager &manager, NodeType type, ReliableSenderStorage storage);
    // result: OK once encoded, TOO_LARGE, NOT_LINKED
    [[nodiscard]] EachSendOutcome send(const TMessage &message);
};
```

  ONE: its stream opened at construction with no target; target set on `onNodeAppeared` of the
  type when it has none; on `onNodeLost` of its target, re-targeted to another node of the type
  heard, if any (`forEachNodeOf`); `onTargetForgotten` overridden: `retarget(std::nullopt)`,
  records kept. EACH: at construction and on `onNodeAppeared` of the type, a stream opened for
  the node if it has none (none free: `refusedNoStream` + 1); `send` pushes into every open
  stream; `onTargetForgotten` of the base closes the stream.

  `MultiDroneFixture`: a ground (`BACKEND`) whose one `MemoryLink` is joined to three drones,
  one to several as UDP is, each drone greeting the ground; run in the thread of the test as
  `DatalinkFixture` does.

- [ ] **Step 1: Write the failing tests**:
  - `OneSendsToTheBackendHeard`, `OneKeepsItsRecordsWhileNoBackendIsHeard` (sent before the
    ground is heard: delivered once it is).
  - `OneFollowsABackendRestartedWithANewIdentity`: records held when the ground restarts as a
    new id reach the new one, each once.
  - `OneKeepsItsRecordsWhenItsBackendIsForgottenFromAFullTable`: the drone's table full, the old
    ground forgotten before the new one appears: no record dropped, `droppedForgotten == 0`.
  - `EachSendsACopyToEveryDrone` (`MultiDroneFixture`): `taken == 3`, each drone gets every value.
  - `EachGoesOnWhenOneDroneStopsAcknowledging`: one drone's link down: the two others get every
    value; the third's stream ends `FULL` alone.
  - `EachKeepsTheRecordsOfADroneLostButKnown`: a cut of 2 s on one drone: it gets the values
    sent during the cut once heard again.
  - `EachRefusesANewDroneWhenEveryStreamIsTaken` (Review Focus 4): `ReliableSenderBuffers<2, 4>`,
    three drones: `refusedNoStream == 1`, the two streams deliver.
  - `ALogOfDatalinkGoesBackIntoAOneSenderWithNoDeadlock` (Review Focus 1): a log sink in the
    test whose `write()` sends through a `OneOfTypeSender<TestLog>` of the same manager; the
    drone logs a node appeared; the ground gets the line, the test ends.
- [ ] **Step 2: Run them: they fail to compile**
- [ ] **Step 3: Implement**
- [ ] **Step 4: Run every test: pass**
- [ ] **Step 5: Commit** `feat(datalink): send to the first node of a type, or to each`

## Task 8: the logs, the scenario and the programs on the new classes

**Files:**

- Modify: `cpp/lib/diag/include/diag/services/ground_log_sink.hpp` and `.cpp`
  (`OneOfTypeSender<diag_LogLine>` on `NodeType::BACKEND`, its constructor taking a
  `ReliableSenderStorage`), `log_receiver.hpp` and `.cpp` (`ReliableReceiver` of `diag_LogLine`,
  its constructor taking `std::span<ReliableReceiveState>`), `cpp/lib/diag/tests/test_ground_log.cpp`,
  `cpp/lib/datalink/tests/board_scenario.hpp`, `tests/test_datalink_manager.cpp` (the ground
  tests now on `OneOfTypeSender` and `ReliableReceiver`, same names and asserts),
  `cpp/app/backend/main.cpp` (a `ReliableReceiverBuffers<NODES>` for the receiver),
  `cpp/app/flight-controller/sim/main.cpp`, `cpp/lib/datalink/tests/stm32f405/main.cpp`,
  `cpp/lib/datalink/tests/esp32c3/datalink_check.cpp`, `cpp/node/stm32f405/startup.cpp` if it
  names a ground class

**Interfaces:**

- Consumes: Tasks 5 to 7.

- [ ] **Step 1: Move each user**, test by test, keeping every existing assert
- [ ] **Step 2: Build `linux`, `stm32f405`, `esp32c3`; run every test: pass**, the board
  scenario included
- [ ] **Step 3: Run the simulation end to end**: the backend, then a simulated
  `flight-controller`; the log file of the backend holds its lines. Stop the backend 3 s and
  start it again: every line the drone wrote is in one of the two log files, none twice in the
  same file (QG-3)
- [ ] **Step 4: Commit** `refactor(datalink): send the logs through the reliable delivery`

## Task 9: remove the ground delivery

**Files:**

- Delete: `ground_sender.hpp`, `ground_sender_base.*`, `ground_watch.*`
- Modify: `datalink_manager.hpp/.cpp` (remove `watchGround`, `linkSender`, `unlinkSender`,
  `linkWatch(GroundWatch&)`, `pushGround`, `runGroundSenders`, `sendRecord`, `sendGroundAck`,
  `onGroundRecord`, `onGroundAck`, `backendHeard`, the `BACKEND` branches of `onWakeUp` and
  `onAppeared`, `m_groundReceivers`, `m_firstSender`, `m_firstGroundWatch`),
  `models/datalink_storage.hpp` (no `groundReceivers`), `models/datalink_buffers.hpp` (no
  `GROUND_RECEIVERS` parameter), `models/datalink_counters.hpp` (no `ground`), every
  `DatalinkBuffers<...>` of the tests, the programs and the checks, `CMakeLists.txt`

- [ ] **Step 1: Remove**; the records and acks no service takes are counted in `notTaken`
- [ ] **Step 2: Check no node type is left**

Run: `grep -nE 'NodeType::' cpp/lib/datalink/src/services/{datalink_manager,reliable_*}.cpp cpp/lib/datalink/include/datalink/services/{datalink_manager,reliable_*}.hpp`
Expected: no output.

- [ ] **Step 3: Build the three presets, run every test, the three lints: pass**
- [ ] **Step 4: Commit** `refactor(datalink): remove the ground delivery from the manager`

## Task 10: the boards

Needs both boards plugged; if one is not, say so and leave its measures as TBD in the doc.

- [ ] **Step 1: Flash and run each board check** (`scripts/flash.sh stm32f405
  datalink-board-check`, then the esp32c3 check), as
  [build](../../process/build.md#commands) says: the scenario passes on each.
- [ ] **Step 2: Read the free stack of the task of `datalink`** on each: the `gateway` on the
  flight controller board keeps a quarter of its 1024 words free, and on the Wi-Fi module a
  quarter of its 3584 bytes; if not, raise `STACK_DEPTH` and say by how much.
- [ ] **Step 3: Note the measures** for Task 11; commit any change of `STACK_DEPTH`:
  `fix(datalink): size the stack of the task of datalink for the reliable delivery`

## Task 11: the docs

**Files:**

- Modify: `docs/architecture/components/datalink.md`, `docs/decisions/0005-the-protocol-of-datalink.md`,
  `docs/architecture/components/diag.md`, `docs/specs/glossary.md`, and every doc that the
  check below finds

- [ ] **Step 1: Find every mention**

Run:

```sh
grep -rniE 'ground delivery|GroundSender|GroundWatch|GroundRecord|GroundAck' docs cpp --include=*.md
grep -rnE 'GROUND_(RETRY|WINDOW|ACK_PERIOD|PAYLOAD_SIZE)' docs cpp --include=*.md
```

Expected after Step 3: only the two specs and the two plans of `docs/superpowers`.

- [ ] **Step 2: Write `datalink.md`** as the spec's [Docs to update](../specs/2026-12-09-datalink-reliable-delivery-design.md#docs-to-update)
  lists: "The reliable delivery" in place of "The ground delivery", the service hook in "The
  layers" and "The thread and the lock", the counters, the memory (no `GROUND_RECEIVERS`), the
  values, the board scenario, the stacks measured in Task 10, the risks
- [ ] **Step 3: Amend ADR-0005**, still `proposed`: the third option of "Where the guarantee of
  delivery lives" becomes a reliable delivery towards one node, any node; its decision and its
  consequences follow (a message from the ground to a drone can now be reliable from end to
  end, through the reliable sender)
- [ ] **Step 4: Update `diag.md`, the glossary, and the rest Step 1 found**
- [ ] **Step 5: Run `scripts/lint-markdown.sh`: clean**
- [ ] **Step 6: Commit** `docs(datalink): describe the reliable delivery to any node`
