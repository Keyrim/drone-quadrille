#pragma once

#include "rc/models/rc_channels.hpp"
#include "rc/services/abs_rc_backend.hpp"
#include "rc/services/abs_rc_backend_listener.hpp"

#include <cstddef>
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
            if (item.dropped)
            {
                m_listener->onFrameDropped();
            }
            else
            {
                m_listener->onFrame(item.channels);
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
        m_pending.push_back({.channels = channels, .dropped = false});
        m_listener->onReceivedFromInterrupt();
    }

    /** @brief Give a frame dropped, and tell that bytes came */
    void receiveDropped()
    {
        m_pending.push_back({.channels = {}, .dropped = true});
        m_listener->onReceivedFromInterrupt();
    }

    StartResult startResult{StartResult::OK}; ///< What start() returns
    std::size_t starts{0};                    ///< How many times start() was called
    std::size_t takes{0};                     ///< How many times take() was called

  private:
    /** @brief A frame waiting for take() */
    struct Item
    {
        RcChannels channels; ///< The channels, of a valid frame
        bool dropped;        ///< A frame dropped, no channels
    };

    AbsRcBackendListener *m_listener{nullptr};
    std::vector<Item> m_pending;
};

} // namespace quadrille::rc
