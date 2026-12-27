#include "rc/linux/evdev_radio_port.hpp"

#include "rc/linux/abs_usb_radio_port.hpp"
#include "rc/linux/usb_radio_channels.hpp"
#include "rc/linux/usb_radio_map.hpp"
#include "rc/linux/usb_radio_state.hpp"
#include "rc/linux/usb_transfers.hpp"

#include <fcntl.h>
#include <linux/input-event-codes.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <sys/poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <bitset>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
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

    /** @brief The outcome of hold() */
    enum class HoldResult : std::uint8_t
    {
        OK,
        TAKEN, ///< Another program holds it
        FAILED ///< The device refused, or is gone
    };

    /**
     * @brief Ask something of a device
     * @param device The device, open
     * @param request One of the EVIOCG of linux/input.h
     * @param answer Where the kernel writes the answer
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

    /** @brief The numbers of the event devices, lowest first; none when their folder cannot be
     *         read */
    std::vector<unsigned> deviceNumbers()
    {
        std::vector<unsigned> numbers;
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
                numbers.push_back(number);
            }
        }
        std::ranges::sort(numbers);
        return numbers;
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

    /** @brief Hold a device: the kernel gives it to no other program until it is closed */
    HoldResult hold(int device)
    {
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,hicpp-vararg): ioctl() is variadic
        if (::ioctl(device, EVIOCGRAB, 1) == 0)
        {
            return HoldResult::OK;
        }
        return errno == EBUSY ? HoldResult::TAKEN : HoldResult::FAILED;
    }

    /**
     * @brief Tell, without waiting, whether a radio has reported something since it was opened
     * @note The kernel answers POLLIN once the events of a whole report are there. Nothing reads
     *       them, then nor later: where the inputs are is asked instead, and the kernel drops the
     *       oldest events by itself.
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
     * @param device The radio, which has reported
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

AbsUsbRadioPort::OpenResult EvdevRadioPort::open(const UsbRadioMap &map)
{
    close();
    bool isTaken = false;
    for (const unsigned number : deviceNumbers())
    {
        const std::string file = std::string{EVENT_DEVICE} + std::to_string(number);
        const std::string path = std::string{FOLDER} + '/' + file;
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg,hicpp-vararg): open() is variadic
        const int device = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (device < 0)
        {
            continue;
        }
        const UsbDeviceInputs inputs = inputsOf(device);
        // Only what is a radio is held: a keyboard held would be lost for the whole laptop.
        const HoldResult held = isRadio(inputs, map) ? hold(device) : HoldResult::FAILED;
        if (held == HoldResult::OK)
        {
            m_device = device;
            m_axes = inputs.axes;
            m_name = nameOf(device);
            m_transfersFile =
                transfersFileOf(std::filesystem::path{DESCRIPTIONS} / file / "device");
            return OpenResult::OK;
        }
        isTaken = isTaken || held == HoldResult::TAKEN;
        ::close(device);
    }
    return isTaken ? OpenResult::TAKEN : OpenResult::NONE;
}

AbsUsbRadioPort::ReadResult EvdevRadioPort::read(UsbRadioState &state)
{
    if (m_device < 0)
    {
        return ReadResult::GONE;
    }
    // Asked until it has reported, and never again before the next open(): a radio that is still
    // reports nothing.
    ReadResult result = m_hasReported ? ReadResult::OK : firstReport(m_device);
    if (result == ReadResult::OK)
    {
        m_hasReported = true;
        result = readInputs(m_device, m_axes, state);
    }
    if (result == ReadResult::GONE)
    {
        close();
    }
    return result;
}

std::string_view EvdevRadioPort::name() const
{
    return m_name;
}

std::optional<std::uint32_t> EvdevRadioPort::transfers() const
{
    return transfersIn(m_transfersFile);
}

void EvdevRadioPort::close()
{
    if (m_device < 0)
    {
        return;
    }
    // The kernel frees the radio with it.
    ::close(m_device);
    m_device = -1;
    m_hasReported = false;
    m_axes.reset();
    m_name.clear();
    m_transfersFile.clear();
}

} // namespace quadrille::rc
