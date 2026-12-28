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
        hold();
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
        hold();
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
        if (profile()->needsFirstReport)
        {
            m_hasReported = m_isReporting;
            if (!m_hasReported)
            {
                return ReadResult::WAITING;
            }
            state = *m_plugged;
            return ReadResult::OK;
        }
        // One that is not waited for goes through the worst order, whatever the test: it is read
        // before its first report, then as that report comes, after the port asked whether there
        // was one, then once the port knows of it.
        const bool isReportThere = m_isReporting && m_isRead;
        state = isReportThere ? *m_plugged : BeforeAnyReport(*m_plugged);
        m_hasReported = isReportThere && m_isReportRead;
        m_isReportRead = isReportThere;
        m_isRead = true;
        return ReadResult::OK;
    }

    [[nodiscard]] bool hasReported() const override
    {
        return m_isHeld && m_hasReported;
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

    /**
     * @brief Plug a radio in, free, which reports as soon as it is held, or move the inputs of the
     *        one plugged in, which reports them
     * @note One that is not waited for is read twice before hasReported() tells it: first with what
     *       Linux knows of it before any report, no button down.
     * @param state Where its inputs are
     */
    void plug(const UsbRadioState &state)
    {
        m_plugged = state;
        m_isTaken = false;
        m_isReporting = true;
    }

    /**
     * @brief Plug a radio in, free, which reports nothing until plug() moves its inputs
     * @param state Where its inputs are, which Linux does not know: read() gives no button down
     *        and each axis at 0 meanwhile, or WAITING, as its profile says
     */
    void plugSilent(const UsbRadioState &state = {})
    {
        m_plugged = state;
        m_isTaken = false;
        m_isReporting = false;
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

    /** @brief What Linux knows of a radio before its first report: the ranges of its axes only */
    static UsbRadioState BeforeAnyReport(const UsbRadioState &inputs)
    {
        UsbRadioState state;
        for (std::size_t code = 0; code < inputs.axes.size(); ++code)
        {
            const std::optional<UsbAxis> &axis = inputs.axes.at(code);
            if (axis.has_value())
            {
                state.axes.at(code) = {.value = 0, .min = axis->min, .max = axis->max};
            }
        }
        return state;
    }

    /** @brief Hold the radio plugged in, of which nothing was read yet */
    void hold()
    {
        m_isHeld = true;
        m_isRead = false;
        m_isReportRead = false;
        m_hasReported = false;
    }

    std::optional<Newer> m_newer;           ///< Empty when none is there, or once it is held
    std::optional<UsbRadioState> m_plugged; ///< The state of the radio; empty when none is there
    bool m_isTaken{false};                  ///< Whether another program holds it
    bool m_isHeld{false};                   ///< Whether open() took it, until it is gone
    bool m_isReporting{false};              ///< Whether it reports where its inputs are
    bool m_isRead{false};                   ///< Whether it was read since it is held
    bool m_isReportRead{false};             ///< Whether the last read gave what it reported
    bool m_hasReported{false};              ///< What hasReported() gives
};

} // namespace quadrille::rc
