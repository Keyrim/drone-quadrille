#pragma once

#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace quadrille::rc
{

/**
 * @brief The USB port of a radio for the tests: the test plugs a radio in, unplugs it, or has
 *        another program hold it
 * @note Allocates: on the laptop only.
 */
class FakeUsbRadioPort final : public AbsUsbRadioPort
{
  public:
    [[nodiscard]] OpenResult open(const UsbRadioMap &map) override
    {
        ++opens;
        lastMap = map;
        if (!m_plugged.has_value())
        {
            return OpenResult::NONE;
        }
        if (m_isTaken)
        {
            return OpenResult::TAKEN;
        }
        m_isHeld = true;
        return OpenResult::OK;
    }

    [[nodiscard]] ReadResult read(UsbRadioState &state) override
    {
        // As the real one: a radio gone is closed, and one not held gives nothing.
        m_isHeld = m_isHeld && m_plugged.has_value();
        if (!m_isHeld)
        {
            return ReadResult::GONE;
        }
        if (!m_hasReported)
        {
            return ReadResult::WAITING;
        }
        state = *m_plugged;
        return ReadResult::OK;
    }

    [[nodiscard]] std::string_view name() const override
    {
        return m_isHeld ? std::string_view{radioName} : std::string_view{};
    }

    [[nodiscard]] std::optional<std::uint32_t> transfers() const override
    {
        return m_isHeld ? transferCount : std::nullopt;
    }

    /** @brief Plug a radio in, free, which reports at once, or move the inputs of the one plugged
     *         in, which reports them */
    void plug(const UsbRadioState &state)
    {
        m_plugged = state;
        m_isTaken = false;
        m_hasReported = true;
    }

    /** @brief Plug a radio in, free, which reports nothing until plug() moves its inputs */
    void plugSilent()
    {
        m_plugged.emplace();
        m_isTaken = false;
        m_hasReported = false;
    }

    /** @brief Plug a radio in, held by another program */
    void plugTaken(const UsbRadioState &state)
    {
        m_plugged = state;
        m_isTaken = true;
    }

    /** @brief Unplug the radio */
    void unplug()
    {
        m_plugged.reset();
    }

    std::string radioName{"Radio of the test"}; ///< The name of the radio
    std::size_t opens{0};                       ///< How many times open() was called
    UsbRadioMap lastMap{};                      ///< The map last given to open()
    /** @brief The transfers of the radio; none by default, as a radio whose count is not known */
    std::optional<std::uint32_t> transferCount;

  private:
    std::optional<UsbRadioState> m_plugged; ///< The state of the radio; empty when none is there
    bool m_isTaken{false};                  ///< Whether another program holds it
    bool m_isHeld{false};                   ///< Whether open() took it, until it is gone
    bool m_hasReported{false};              ///< Whether it reported where its inputs are
};

} // namespace quadrille::rc
