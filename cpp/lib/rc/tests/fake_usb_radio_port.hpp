#pragma once

#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_radio_profile.hpp"
#include "rc/linux/usb_radio_state.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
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
    [[nodiscard]] OpenResult open(std::span<const UsbRadioProfile> profiles) override
    {
        ++opens;
        lastProfiles = profiles;
        m_isHeld = false;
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

    [[nodiscard]] OpenResult openNewer(std::span<const UsbRadioProfile> profiles) override
    {
        ++newerLooks;
        lastProfiles = profiles;
        if (!m_newer.has_value())
        {
            return OpenResult::NONE;
        }
        // The one held before is freed, and no more there for the test.
        const Newer newer = *m_newer;
        m_newer.reset();
        plug(newer.state);
        profileIndex = newer.profile;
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
        if (!m_hasReported && profile()->needsFirstReport)
        {
            return ReadResult::WAITING;
        }
        state = *m_plugged;
        return ReadResult::OK;
    }

    [[nodiscard]] const UsbRadioProfile *profile() const override
    {
        return m_isHeld ? &lastProfiles[profileIndex] : nullptr;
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

    /**
     * @brief Plug a radio in, free, which reports nothing until plug() moves its inputs
     * @param state What Linux knows of it meanwhile, which read() gives only when its profile says
     *        that it may be trusted
     */
    void plugSilent(const UsbRadioState &state = {})
    {
        m_plugged = state;
        m_isTaken = false;
        m_hasReported = false;
    }

    /** @brief Plug a radio in, held by another program */
    void plugTaken(const UsbRadioState &state)
    {
        m_plugged = state;
        m_isTaken = true;
    }

    /**
     * @brief Plug another radio in, free, which reports at once, while one is held: the next
     *        openNewer() holds it in the place of that one
     * @param state Where its inputs are
     * @param profile The profile that it fits
     */
    void plugNewer(const UsbRadioState &state, std::size_t profile)
    {
        m_newer = {.state = state, .profile = profile};
    }

    /** @brief Unplug the radio */
    void unplug()
    {
        m_plugged.reset();
    }

    std::string radioName{"Radio of the test"};    ///< The name of the radio
    std::size_t opens{0};                          ///< How many times open() was called
    std::size_t newerLooks{0};                     ///< How many times openNewer() was called
    std::size_t profileIndex{0};                   ///< The profile that the radio plugged in fits
    std::span<const UsbRadioProfile> lastProfiles; ///< The profiles last given
    /** @brief The transfers of the radio; none by default, as a radio whose count is not known */
    std::optional<std::uint32_t> transferCount;

  private:
    /** @brief A radio plugged in after the one held */
    struct Newer
    {
        UsbRadioState state;   ///< Where its inputs are
        std::size_t profile{}; ///< The profile that it fits
    };

    std::optional<Newer> m_newer;           ///< Empty when none is there, or once it is held
    std::optional<UsbRadioState> m_plugged; ///< The state of the radio; empty when none is there
    bool m_isTaken{false};                  ///< Whether another program holds it
    bool m_isHeld{false};                   ///< Whether open() took it, until it is gone
    bool m_hasReported{false};              ///< Whether it reported where its inputs are
};

} // namespace quadrille::rc
