#pragma once

#include "rc/models/rc_channels.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace quadrille::rc
{

/**
 * @brief A backend of the radio for the tests: the test gives it frames, then tells the listener
 *        that bytes came, as the interrupt would; take() hands them over in the thread of the test
 * @note Allocates: on the laptop only.
 */
class FakeRcBackend : public AbsRcBackend
{
  public:
    [[nodiscard]] StartResult start(AbsRcBackendListener &listener) override
    {
        ++starts;
        if (startResult == StartResult::OK)
        {
            m_listener = &listener;
        }
        return startResult;
    }

    void take() override
    {
        ++takes;
        // Handed over from a copy: a listener may feed more while it is called.
        std::vector<Item> items;
        items.swap(m_pending);
        for (const Item &item : items)
        {
            switch (item.kind)
            {
                case Item::Kind::FRAME:
                    m_listener->onFrame(item.channels);
                    break;
                case Item::Kind::DROPPED:
                    m_listener->onFrameDropped();
                    break;
                case Item::Kind::SOURCE_CHANGED:
                    m_listener->onSourceChanged();
                    break;
            }
        }
    }

    [[nodiscard]] RcBackendCounters counters() const override
    {
        return {};
    }

    /** @brief Give a valid frame, and tell that bytes came */
    void receive(const RcChannels &channels)
    {
        m_pending.push_back({.kind = Item::Kind::FRAME, .channels = channels});
        m_listener->onReceivedFromInterrupt();
    }

    /** @brief Give a frame dropped, and tell that bytes came */
    void receiveDropped()
    {
        m_pending.push_back({.kind = Item::Kind::DROPPED, .channels = {}});
        m_listener->onReceivedFromInterrupt();
    }

    /** @brief Have the frames to come be of another radio, and tell that there is something to
     *         take */
    void changeSource()
    {
        m_pending.push_back({.kind = Item::Kind::SOURCE_CHANGED, .channels = {}});
        m_listener->onReceivedFromInterrupt();
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    std::size_t starts{0};                    ///< How many times start() was called
    std::size_t takes{0};                     ///< How many times take() was called

  private:
    /** @brief A call of the listener waiting for take() */
    struct Item
    {
        /** @brief Which call */
        enum class Kind : std::uint8_t
        {
            FRAME,         ///< A valid frame
            DROPPED,       ///< A frame dropped
            SOURCE_CHANGED ///< The next frames are of another radio
        };

        Kind kind;           ///< Which call
        RcChannels channels; ///< The channels, of a valid frame
    };

    AbsRcBackendListener *m_listener{nullptr};
    std::vector<Item> m_pending;
};

} // namespace quadrille::rc
