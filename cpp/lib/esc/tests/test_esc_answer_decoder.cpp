#include "esc/types/esc_answer.hpp"
#include "esc/utilities/esc_answer_decoder.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace quadrille::esc
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the bytes of the
// answers and the values they give

namespace
{

    /** 25 degC, 16.8 V, 1.23 A, 456 mAh, 78 900 electrical turns a minute, then the checksum */
    constexpr std::array<std::uint8_t, 10> KNOWN{
        0x19, 0x06, 0x90, 0x00, 0x7B, 0x01, 0xC8, 0x03, 0x15, 0xB1};

    std::vector<std::uint8_t> asBytes(std::string_view text)
    {
        return {text.begin(), text.end()};
    }

} // namespace

TEST(EscAnswerDecoderTest, TheChecksumIsTheOneOfTheReferences)
{
    constexpr std::string_view CHECK{"123456789"}; // the check of CRC-8, polynomial 0x07, from 0
    EXPECT_EQ(escChecksumOf(asBytes(CHECK)), 0xF4);
}

TEST(EscAnswerDecoderTest, AKnownAnswer)
{
    const DecodedEscAnswer decoded = decodeEscAnswer(KNOWN);
    EXPECT_EQ(decoded.answer, EscAnswer::VALID);
    EXPECT_FLOAT_EQ(decoded.report.temperature, 25.0F);
    EXPECT_FLOAT_EQ(decoded.report.voltage, 16.8F);
    EXPECT_FLOAT_EQ(decoded.report.current, 1.23F);
    EXPECT_FLOAT_EQ(decoded.report.consumption, 456.0F);
    EXPECT_FLOAT_EQ(decoded.report.electricalSpeed, 78'900.0F);
}

TEST(EscAnswerDecoderTest, TheHighestValues)
{
    constexpr std::array<std::uint8_t, 10>
        HIGHEST{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xD8};
    const DecodedEscAnswer decoded = decodeEscAnswer(HIGHEST);
    EXPECT_EQ(decoded.answer, EscAnswer::VALID);
    EXPECT_FLOAT_EQ(decoded.report.temperature, 255.0F);
    EXPECT_FLOAT_EQ(decoded.report.voltage, 655.35F);
    EXPECT_FLOAT_EQ(decoded.report.current, 655.35F);
    EXPECT_FLOAT_EQ(decoded.report.consumption, 65'535.0F);
    EXPECT_FLOAT_EQ(decoded.report.electricalSpeed, 6'553'500.0F);
}

TEST(EscAnswerDecoderTest, AVoltageOfZeroIsValid)
{
    constexpr std::array<std::uint8_t, 10>
        NO_VOLTAGE{0x19, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3D};
    const DecodedEscAnswer decoded = decodeEscAnswer(NO_VOLTAGE);
    EXPECT_EQ(decoded.answer, EscAnswer::VALID);
    EXPECT_FLOAT_EQ(decoded.report.temperature, 25.0F);
    EXPECT_FLOAT_EQ(decoded.report.voltage, 0.0F);
}

TEST(EscAnswerDecoderTest, TenBytesAtZero)
{
    constexpr std::array<std::uint8_t, 10> ZEROS{};
    EXPECT_EQ(decodeEscAnswer(ZEROS).answer, EscAnswer::ALL_ZERO);
}

TEST(EscAnswerDecoderTest, NoByte)
{
    EXPECT_EQ(decodeEscAnswer({}).answer, EscAnswer::NONE);
}

TEST(EscAnswerDecoderTest, WrongSizes)
{
    EXPECT_EQ(decodeEscAnswer(std::span{KNOWN}.first(9)).answer, EscAnswer::WRONG_SIZE);

    std::vector<std::uint8_t> longer(KNOWN.begin(), KNOWN.end());
    longer.push_back(0x00);
    EXPECT_EQ(decodeEscAnswer(longer).answer, EscAnswer::WRONG_SIZE);
}

TEST(EscAnswerDecoderTest, EachBitCounts)
{
    for (std::size_t bit = 0; bit < KNOWN.size() * 8; ++bit)
    {
        std::array<std::uint8_t, 10> flipped = KNOWN;
        flipped.at(bit / 8) = static_cast<std::uint8_t>(flipped.at(bit / 8) ^ (1U << (bit % 8)));
        EXPECT_EQ(decodeEscAnswer(flipped).answer, EscAnswer::WRONG_CHECKSUM) << "bit " << bit;
    }
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::esc
