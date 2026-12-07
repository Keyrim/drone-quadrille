#pragma once

#include "datalink/services/abs_link_layer_listener.hpp"
#include "datalink/types/delivery.hpp"
#include "datalink/types/neighbour.hpp"
#include "time/types/clocks.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::datalink
{

/** @brief What a link layer told its listener, kept by RecordingLinkLayerListener */
struct LinkLayerEvent
{
    /** @brief Which call */
    enum class Kind : std::uint8_t
    {
        ENVELOPE,    ///< onEnvelope()
        UP,          ///< onNeighbourUp()
        DOWN,        ///< onNeighbourDown()
        INCOMPATIBLE ///< onIncompatible()
    };

    Kind kind{};                             ///< Which call
    std::uint8_t link{};                     ///< The index of the link layer
    Neighbour neighbour{};                   ///< The neighbour
    Delivery delivery{};                     ///< ENVELOPE: how it came
    std::vector<std::uint8_t> envelope;      ///< ENVELOPE: its bytes
    std::uint8_t version{};                  ///< INCOMPATIBLE: the version of the neighbour
    time::TimePoint<time::SystemClock> time; ///< ENVELOPE, UP: the time given
};

/**
 * @brief A listener of a link layer for the tests: keeps every call, in order
 * @note Allocates: on the laptop only.
 */
class RecordingLinkLayerListener final : public AbsLinkLayerListener
{
  public:
    RecordingLinkLayerListener() = default;
    ~RecordingLinkLayerListener() = default;
    RecordingLinkLayerListener(const RecordingLinkLayerListener &) = delete;
    RecordingLinkLayerListener(RecordingLinkLayerListener &&) = delete;
    RecordingLinkLayerListener &operator=(const RecordingLinkLayerListener &) = delete;
    RecordingLinkLayerListener &operator=(RecordingLinkLayerListener &&) = delete;

    void onEnvelope(std::uint8_t link,
                    Neighbour from,
                    Delivery delivery,
                    std::span<const std::uint8_t> envelope,
                    time::TimePoint<time::SystemClock> now) override
    {
        LinkLayerEvent &event = record(LinkLayerEvent::Kind::ENVELOPE, link, from);
        event.delivery = delivery;
        event.envelope.assign(envelope.begin(), envelope.end());
        event.time = now;
    }

    void onNeighbourUp(std::uint8_t link,
                       Neighbour neighbour,
                       time::TimePoint<time::SystemClock> now) override
    {
        record(LinkLayerEvent::Kind::UP, link, neighbour).time = now;
    }

    void onNeighbourDown(std::uint8_t link, Neighbour neighbour) override
    {
        record(LinkLayerEvent::Kind::DOWN, link, neighbour);
    }

    void onIncompatible(std::uint8_t link, Neighbour neighbour, std::uint8_t version) override
    {
        record(LinkLayerEvent::Kind::INCOMPATIBLE, link, neighbour).version = version;
    }

    /**
     * @brief Get every call kept, in order
     * @return The calls since the listener was made or cleared
     */
    [[nodiscard]] const std::vector<LinkLayerEvent> &events() const
    {
        return m_events;
    }

    /**
     * @brief Get the kinds of the calls kept, in order
     * @return One kind per call
     */
    [[nodiscard]] std::vector<LinkLayerEvent::Kind> kinds() const
    {
        std::vector<LinkLayerEvent::Kind> kinds;
        kinds.reserve(m_events.size());
        for (const LinkLayerEvent &event : m_events)
        {
            kinds.push_back(event.kind);
        }
        return kinds;
    }

    /**
     * @brief Count the calls of a kind
     * @param kind The kind
     * @return The count since the listener was made or cleared
     */
    [[nodiscard]] std::size_t count(LinkLayerEvent::Kind kind) const
    {
        return static_cast<std::size_t>(
            std::ranges::count_if(m_events, [kind](const LinkLayerEvent &event) {
                return event.kind == kind;
            }));
    }

    /** @brief Forgets the calls kept */
    void clear()
    {
        m_events.clear();
    }

  private:
    /** @brief Keeps a new call, and gives it to be completed */
    LinkLayerEvent &record(LinkLayerEvent::Kind kind, std::uint8_t link, Neighbour neighbour)
    {
        LinkLayerEvent &event = m_events.emplace_back();
        event.kind = kind;
        event.link = link;
        event.neighbour = neighbour;
        return event;
    }

    std::vector<LinkLayerEvent> m_events;
};

} // namespace quadrille::datalink
