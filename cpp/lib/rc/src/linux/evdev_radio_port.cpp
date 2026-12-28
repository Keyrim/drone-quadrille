#include "rc/linux/evdev_radio_port.hpp"

#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_plugging.hpp"
#include "rc/linux/usb_radio_channels.hpp"
#include "rc/linux/usb_radio_choice.hpp"
#include "rc/linux/usb_radio_profile.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/linux/usb_transfers.hpp"

#include <fcntl.h>
#include <linux/input-event-codes.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <sys/poll.h>
#include <unistd.h>

#include <array>
#include <bit>
#include <bitset>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace quadrille::rc
{

namespace
{

    using ReadResult = AbsUsbRadioPort::ReadResult;

    /** @brief Where Linux puts its input devices */
    constexpr std::string_view FOLDER = "/dev/input";

    /** @brief What the name of an event device starts with, before its number */
    constexpr std::string_view EVENT_DEVICE = "event";

    /** @brief Where Linux describes its input devices, by the same names */
    constexpr std::string_view DESCRIPTIONS = "/sys/class/input";

    /** @brief The bits of a word in which the kernel gives which inputs a device has */
    constexpr std::size_t WORD_BITS = std::numeric_limits<unsigned long>::digits;

    /** @brief The words in which the kernel gives COUNT bits */
    template <std::size_t COUNT>
    using KernelBits = std::array<unsigned long, (COUNT + WORD_BITS - 1) / WORD_BITS>;

    /**
     * @brief Ask something of a device
     * @param device The device, open
     * @param request One of the EVIOCG or EVIOCS of linux/input.h
     * @param answer Where the kernel writes the answer, or reads what is asked
     * @return As ioctl(): less than 0 when it failed
     */
    template <typename T>
    int ask(int device, unsigned long request, T *answer)
    {
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,hicpp-vararg): ioctl() is variadic
        return ::ioctl(device, request, answer);
    }

    /** @brief The bits given by the kernel, by their number */
    template <std::size_t COUNT>
    std::bitset<COUNT> bitsOf(const KernelBits<COUNT> &words)
    {
        std::bitset<COUNT> bits;
        for (std::size_t bit = 0; bit < COUNT; ++bit)
        {
            bits.set(bit, ((words.at(bit / WORD_BITS) >> (bit % WORD_BITS)) & 1UL) != 0);
        }
        return bits;
    }

    /** @brief The name of an event device, in /dev/input as in /sys */
    std::string fileOf(unsigned event)
    {
        return std::string{EVENT_DEVICE} + std::to_string(event);
    }

    /** @brief The link of /sys from an event device to its input device */
    std::filesystem::path linkOf(unsigned event)
    {
        return std::filesystem::path{DESCRIPTIONS} / fileOf(event) / "device";
    }

    /** @brief The event devices, in any order; none when their folder cannot be read */
    std::vector<UsbInputDevice> inputDevices()
    {
        std::vector<UsbInputDevice> devices;
        std::error_code error;
        std::filesystem::directory_iterator entry{FOLDER, error};
        // An error ends the list: the iterator is then the end.
        for (; entry != std::filesystem::directory_iterator{}; entry.increment(error))
        {
            const std::string name = entry->path().filename().string();
            if (!name.starts_with(EVENT_DEVICE))
            {
                continue;
            }
            const std::string_view digits = std::string_view{name}.substr(EVENT_DEVICE.size());
            unsigned number = 0;
            const char *const last = std::to_address(digits.end());
            const auto [end, failure] =
                std::from_chars(std::to_address(digits.begin()), last, number);
            if (failure == std::errc{} && end == last)
            {
                devices.push_back(
                    {.event = number, .plugging = pluggingOf(linkOf(number)).value_or(0)});
            }
        }
        return devices;
    }

    /** @brief The inputs that a device has; none when it does not answer */
    UsbDeviceInputs inputsOf(int device)
    {
        KernelBits<ABS_CNT> axes{};
        KernelBits<KEY_CNT> buttons{};
        if (ask(device, EVIOCGBIT(EV_ABS, sizeof(axes)), axes.data()) < 0 ||
            ask(device, EVIOCGBIT(EV_KEY, sizeof(buttons)), buttons.data()) < 0)
        {
            return {};
        }
        UsbDeviceInputs inputs{.axes = bitsOf<ABS_CNT>(axes), .buttons = bitsOf<KEY_CNT>(buttons)};
        for (std::size_t code = 0; code < inputs.axes.size(); ++code)
        {
            if (!inputs.axes.test(code))
            {
                continue;
            }
            input_absinfo axis{};
            if (ask(device, EVIOCGABS(code), &axis) < 0)
            {
                return {};
            }
            inputs.ranges.at(code) = {.min = axis.minimum, .max = axis.maximum};
        }
        return inputs;
    }

    /** @brief The name of a device */
    std::string nameOf(int device)
    {
        constexpr std::size_t LONGEST = 256;
        // One more than what is asked: the kernel does not end with a 0 a name that it cuts.
        std::array<char, LONGEST + 1> name{};
        if (ask(device, EVIOCGNAME(LONGEST), name.data()) < 0)
        {
            return "a joystick without a name";
        }
        return name.data();
    }

    /**
     * @brief Hold a radio: the kernel gives it to no other program until it is closed
     * @param device The radio, open
     * @return OK, TAKEN, or REFUSED when the device refused, or is gone
     */
    UsbRadioChoice::Attempt hold(int device)
    {
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,hicpp-vararg): ioctl() is variadic
        if (::ioctl(device, EVIOCGRAB, 1) == 0)
        {
            return UsbRadioChoice::Attempt::OK;
        }
        return errno == EBUSY ? UsbRadioChoice::Attempt::TAKEN : UsbRadioChoice::Attempt::REFUSED;
    }

    /**
     * @brief Have the kernel keep the reports of the Xbox button from this program
     * @note The driver xpad gives that button a report of its own, which tells nothing of the other
     *       buttons. Taken for the first report, it would have a button held since before the
     *       opening read as up, then as down: a press that nobody made. Where that button is can
     *       still be asked. When the kernel refuses, nothing else changes.
     */
    void hideXboxButton(int device)
    {
        KernelBits<KEY_CNT> shown{};
        shown.fill(~0UL);
        shown.at(BTN_MODE / WORD_BITS) &= ~(1UL << (BTN_MODE % WORD_BITS));
        const input_mask mask{.type = EV_KEY,
                              .codes_size = sizeof(shown),
                              .codes_ptr = std::bit_cast<std::uintptr_t>(shown.data())};
        static_cast<void>(ask(device, EVIOCSMASK, &mask));
    }

    /** @brief The first profile that a device fits; null when it is not a radio known */
    const UsbRadioProfile *profileOf(const UsbDeviceInputs &inputs,
                                     std::span<const UsbRadioProfile> profiles)
    {
        for (const UsbRadioProfile &profile : profiles)
        {
            if (isRadio(inputs, profile.map))
            {
                return &profile;
            }
        }
        return nullptr;
    }

    /**
     * @brief Tell, without waiting, whether a radio has reported something since it was opened
     * @note The kernel answers POLLIN once the events of a whole report are there. Nothing reads
     *       them, then nor later: where the inputs are is asked instead, and the kernel drops the
     *       oldest events by itself. To ask which buttons are pressed drops those of the buttons,
     *       but never the end of the first report: this still answers OK after it.
     * @return OK when it has, WAITING when it has not, GONE when it is gone
     */
    ReadResult firstReport(int device)
    {
        constexpr int NO_WAIT = 0;
        pollfd events{.fd = device, .events = POLLIN, .revents = 0};
        if (::poll(&events, 1, NO_WAIT) < 0)
        {
            // A signal cut the call short: the radio is still there, and is asked again.
            return errno == EINTR ? ReadResult::WAITING : ReadResult::GONE;
        }
        if ((events.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0)
        {
            return ReadResult::GONE;
        }
        return (events.revents & POLLIN) != 0 ? ReadResult::OK : ReadResult::WAITING;
    }

    /**
     * @brief Ask where the inputs of a radio are
     * @param device The radio
     * @param axes The axes that it has
     * @param state Set only when it is OK
     * @return OK, or GONE
     */
    ReadResult readInputs(int device, const std::bitset<ABS_CNT> &axes, UsbRadioState &state)
    {
        UsbRadioState inputs;
        for (std::size_t code = 0; code < axes.size(); ++code)
        {
            if (!axes.test(code))
            {
                continue;
            }
            input_absinfo axis{};
            if (ask(device, EVIOCGABS(code), &axis) < 0)
            {
                return ReadResult::GONE;
            }
            inputs.axes.at(code) = {.value = axis.value, .min = axis.minimum, .max = axis.maximum};
        }
        KernelBits<KEY_CNT> pressed{};
        if (ask(device, EVIOCGKEY(sizeof(pressed)), pressed.data()) < 0)
        {
            return ReadResult::GONE;
        }
        inputs.pressed = bitsOf<KEY_CNT>(pressed);
        state = inputs;
        return ReadResult::OK;
    }

} // namespace

EvdevRadioPort::~EvdevRadioPort()
{
    close();
}

AbsUsbRadioPort::OpenResult EvdevRadioPort::open(std::span<const UsbRadioProfile> profiles)
{
    close();
    return m_choice.chooseAny(inputDevices(), [this, profiles](const UsbInputDevice &device) {
        return tryToHold(device, profiles);
    });
}

AbsUsbRadioPort::OpenResult EvdevRadioPort::openNewer(std::span<const UsbRadioProfile> profiles)
{
    return m_choice.chooseNewer(inputDevices(), [this, profiles](const UsbInputDevice &device) {
        return tryToHold(device, profiles);
    });
}

AbsUsbRadioPort::ReadResult EvdevRadioPort::read(UsbRadioState &state)
{
    if (!m_radio.has_value())
    {
        return ReadResult::GONE;
    }
    ReadResult result = ReadResult::OK;
    // Asked until it has reported, and never again as long as it is held: a radio that is still
    // reports nothing. Asked before the state is: a report that comes between the two is in the
    // state, and is told at the next read only, so what it changed is never taken for a press.
    if (!m_radio->hasReported)
    {
        result = firstReport(m_radio->device);
        m_radio->hasReported = result == ReadResult::OK;
        if (result == ReadResult::WAITING && !m_radio->profile->needsFirstReport)
        {
            result = ReadResult::OK;
        }
    }
    if (result == ReadResult::OK)
    {
        result = readInputs(m_radio->device, m_radio->axes, state);
    }
    if (result == ReadResult::GONE)
    {
        close();
    }
    return result;
}

bool EvdevRadioPort::hasReported() const
{
    return m_radio.has_value() && m_radio->hasReported;
}

const UsbRadioProfile *EvdevRadioPort::profile() const
{
    return m_radio.has_value() ? m_radio->profile : nullptr;
}

std::string_view EvdevRadioPort::name() const
{
    return m_radio.has_value() ? std::string_view{m_radio->name} : std::string_view{};
}

std::optional<std::uint32_t> EvdevRadioPort::transfers() const
{
    return m_radio.has_value() ? transfersIn(m_radio->transfersFile) : std::nullopt;
}

UsbRadioChoice::Attempt EvdevRadioPort::tryToHold(const UsbInputDevice &device,
                                                  std::span<const UsbRadioProfile> profiles)
{
    const std::string path = std::string{FOLDER} + '/' + fileOf(device.event);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,hicpp-vararg): open() is variadic
    const int opened = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (opened < 0)
    {
        return UsbRadioChoice::Attempt::CLOSED;
    }
    const UsbDeviceInputs inputs = inputsOf(opened);
    const UsbRadioProfile *const profile = profileOf(inputs, profiles);
    // Only what is a radio is held: a keyboard held would be lost for the whole laptop.
    const UsbRadioChoice::Attempt attempt =
        profile != nullptr ? hold(opened) : UsbRadioChoice::Attempt::REFUSED;
    if (attempt != UsbRadioChoice::Attempt::OK)
    {
        ::close(opened);
        return attempt;
    }
    if (!profile->needsFirstReport)
    {
        hideXboxButton(opened);
    }
    Radio radio{.device = opened,
                .profile = profile,
                .axes = inputs.axes,
                .name = nameOf(opened),
                .transfersFile = transfersFileOf(linkOf(device.event))};
    close();
    m_radio = std::move(radio);
    return UsbRadioChoice::Attempt::OK;
}

void EvdevRadioPort::close()
{
    if (!m_radio.has_value())
    {
        return;
    }
    // The kernel frees the radio with it.
    ::close(m_radio->device);
    m_radio.reset();
}

} // namespace quadrille::rc
