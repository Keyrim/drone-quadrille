#pragma once

#include <linux/input-event-codes.h>

#include <array>
#include <bitset>
#include <cstdint>
#include <optional>

namespace quadrille::rc
{

/** @brief The range of the raw values of an axis, as its device declares it */
struct UsbAxisRange
{
    std::int32_t min{}; ///< The low end
    std::int32_t max{}; ///< The high end

    /** @brief Whether two ranges are the same */
    bool operator==(const UsbAxisRange &) const = default;
};

/** @brief An axis of a joystick: where it is, in the range that its device gives */
struct UsbAxis
{
    std::int32_t value{}; ///< Where it is
    std::int32_t min{};   ///< The low end of its range
    std::int32_t max{};   ///< The high end of its range
};

/** @brief Where the inputs of a joystick are, by their code in linux/input-event-codes.h */
struct UsbRadioState
{
    std::array<std::optional<UsbAxis>, ABS_CNT> axes; ///< The axes; empty for one it does not have
    std::bitset<KEY_CNT> pressed;                     ///< The buttons pressed
};

/** @brief The inputs that a device has, by their code in linux/input-event-codes.h */
struct UsbDeviceInputs
{
    std::bitset<ABS_CNT> axes;                  ///< Its axes
    std::bitset<KEY_CNT> buttons;               ///< Its buttons, or its keys
    std::array<UsbAxisRange, ABS_CNT> ranges{}; ///< The range of each of its axes
};

} // namespace quadrille::rc
