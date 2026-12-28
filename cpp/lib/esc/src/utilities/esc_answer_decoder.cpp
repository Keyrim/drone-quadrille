#include "esc/utilities/esc_answer_decoder.hpp"

#include "esc/types/esc_answer.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace quadrille::esc
{

namespace
{

    constexpr std::uint8_t CHECKSUM_POLYNOMIAL{0x07};
    constexpr std::uint8_t TOP_BIT{0x80};
    constexpr unsigned BITS_PER_BYTE{8};

    /** Where each value starts in an answer */
    constexpr std::size_t TEMPERATURE_AT{0};
    constexpr std::size_t VOLTAGE_AT{1};
    constexpr std::size_t CURRENT_AT{3};
    constexpr std::size_t CONSUMPTION_AT{5};
    constexpr std::size_t SPEED_AT{7};

    /** A voltage and a current come in hundredths, a speed in hundreds */
    constexpr float HUNDRED{100.0F};

    /** The count on two bytes, the most significant first */
    float countAt(std::span<const std::uint8_t> bytes, std::size_t at)
    {
        return static_cast<float>((static_cast<unsigned>(bytes[at]) << BITS_PER_BYTE) |
                                  bytes[at + 1]);
    }

} // namespace

std::uint8_t escChecksumOf(std::span<const std::uint8_t> bytes)
{
    std::uint8_t checksum{0};
    for (const std::uint8_t byte : bytes)
    {
        checksum ^= byte;
        for (unsigned bit = 0; bit < BITS_PER_BYTE; ++bit)
        {
            const bool isCarried = (checksum & TOP_BIT) != 0;
            checksum = static_cast<std::uint8_t>(checksum << 1U);
            if (isCarried)
            {
                checksum ^= CHECKSUM_POLYNOMIAL;
            }
        }
    }
    return checksum;
}

DecodedEscAnswer decodeEscAnswer(std::span<const std::uint8_t> bytes)
{
    if (bytes.empty())
    {
        return {.answer = EscAnswer::NONE};
    }
    if (bytes.size() != ESC_ANSWER_SIZE)
    {
        return {.answer = EscAnswer::WRONG_SIZE};
    }
    if (escChecksumOf(bytes.first(ESC_ANSWER_SIZE - 1)) != bytes.back())
    {
        return {.answer = EscAnswer::WRONG_CHECKSUM};
    }
    if (std::ranges::all_of(bytes, [](std::uint8_t byte) { return byte == 0; }))
    {
        return {.answer = EscAnswer::ALL_ZERO};
    }
    return {
        .answer = EscAnswer::VALID,
        .report = {.temperature = static_cast<float>(bytes[TEMPERATURE_AT]),
                   .voltage = countAt(bytes, VOLTAGE_AT) / HUNDRED,
                   .current = countAt(bytes, CURRENT_AT) / HUNDRED,
                   .consumption = countAt(bytes, CONSUMPTION_AT),
                   .electricalSpeed = countAt(bytes, SPEED_AT) * HUNDRED},
    };
}

} // namespace quadrille::esc
