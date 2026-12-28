#include "answering_esc.hpp"
#include "esc/models/esc_answer_counts.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/models/esc_report.hpp"
#include "esc/services/esc_report_line.hpp"
#include "esc/utilities/esc_answer_decoder.hpp"
#include "fake_uart_port.hpp"
#include "uart/services/abs_uart_port.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::esc
{

// NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the outputs, the
// turns, the voltages and the bytes of the answers

namespace
{

    /** The voltage each output answers */
    constexpr std::array<float, ESC_OUTPUTS> VOLTAGES{16.0F, 16.25F, 16.5F, 16.75F};

    std::vector<std::uint8_t> answerWith(float voltage)
    {
        return answerOf(EscReport{.temperature = 25.0F, .voltage = voltage});
    }

    class EscReportLineTest : public ::testing::Test
    {
      protected:
        EscReportLineTest()
        {
            for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
            {
                m_esc.answers.at(output) = answerWith(VOLTAGES.at(output));
            }
        }

        void start()
        {
            ASSERT_EQ(m_line.start(), EscReportLine::StartResult::OK);
        }

        void turns(int count)
        {
            for (int i = 0; i < count; ++i)
            {
                m_line.turn();
            }
        }

        /** The outputs that have a report */
        [[nodiscard]] std::size_t kept() const
        {
            const EscReports reports = m_line.reports();
            return static_cast<std::size_t>(std::ranges::count_if(reports, [](const auto &report) {
                return report.has_value();
            }));
        }

        /** Each output then sends three answers for one request */
        void answerThrice()
        {
            for (auto &answer : m_esc.answers)
            {
                const std::vector<std::uint8_t> one = answer;
                answer.insert(answer.end(), one.begin(), one.end());
                answer.insert(answer.end(), one.begin(), one.end());
            }
        }

        /** The outputs whose counts hold these answers of a wrong size, the last of this size */
        [[nodiscard]] std::size_t withWrongSizes(std::uint32_t answers, std::size_t lastSize) const
        {
            const EscCounts counts = m_line.counts();
            return static_cast<std::size_t>(
                std::ranges::count_if(counts, [answers, lastSize](const EscAnswerCounts &output) {
                    return output.wrongSize == answers && output.lastWrongSize == lastSize;
                }));
        }

        /** The answers judged and dropped, of the four outputs */
        [[nodiscard]] std::uint32_t dropped() const
        {
            std::uint32_t total = 0;
            for (const EscAnswerCounts &counts : m_line.counts())
            {
                total += counts.none + counts.wrongSize + counts.wrongChecksum + counts.allZero;
            }
            return total;
        }

        [[nodiscard]] std::uint32_t valid() const
        {
            std::uint32_t total = 0;
            for (const EscAnswerCounts &counts : m_line.counts())
            {
                total += counts.valid;
            }
            return total;
        }

        std::array<std::uint8_t, EscReportLine::RECEIVE_RING_SIZE> m_ring{};
        uart::FakeUartPort m_port{m_ring};
        AnsweringEsc m_esc{m_port};
        EscReportLine m_line{m_port, m_esc};
    };

    using Outputs = std::vector<std::size_t>;

} // namespace

TEST_F(EscReportLineTest, AsksTheOutputsInTurn)
{
    start();
    turns(9);
    EXPECT_EQ(m_esc.requests, (Outputs{0, 1, 2, 3, 0, 1, 2, 3, 0}));
    EXPECT_EQ(m_line.counts().at(0).requests, 3U);
    EXPECT_EQ(m_line.counts().at(3).requests, 2U);
}

TEST_F(EscReportLineTest, NoReportBeforeAnAnswer)
{
    start();
    turns(1);
    EXPECT_EQ(kept(), 0U);
    EXPECT_EQ(m_line.counts().at(0).requests, 1U);
    EXPECT_EQ(valid(), 0U);
    EXPECT_EQ(dropped(), 0U);
}

TEST_F(EscReportLineTest, EachAnswerInItsReport)
{
    start();
    turns(5);
    const EscReports reports = m_line.reports();
    for (std::size_t output = 0; output < ESC_OUTPUTS; ++output)
    {
        EXPECT_FLOAT_EQ(reports.at(output).value_or(EscReport{}).voltage, VOLTAGES.at(output))
            << "output " << output;
        EXPECT_EQ(m_line.counts().at(output).valid, 1U) << "output " << output;
    }
}

TEST_F(EscReportLineTest, AnAnswerDroppedEmptiesItsReportAlone)
{
    start();
    turns(5);
    m_esc.answers.at(1).clear();
    turns(4);
    const EscReports reports = m_line.reports();
    EXPECT_FALSE(reports.at(1).has_value());
    EXPECT_TRUE(reports.at(0).has_value());
    EXPECT_TRUE(reports.at(2).has_value());
    EXPECT_TRUE(reports.at(3).has_value());
    EXPECT_EQ(m_line.counts().at(1).none, 1U);
    EXPECT_EQ(dropped(), 1U);
}

TEST_F(EscReportLineTest, TheReportComesBack)
{
    start();
    turns(5);
    m_esc.answers.at(1).clear();
    turns(4);
    ASSERT_FALSE(m_line.reports().at(1).has_value());
    m_esc.answers.at(1) = answerWith(VOLTAGES.at(1));
    turns(4);
    EXPECT_FLOAT_EQ(m_line.reports().at(1).value_or(EscReport{}).voltage, VOLTAGES.at(1));
}

TEST_F(EscReportLineTest, EachDroppedAnswerIsCountedByItsReason)
{
    m_esc.answers.at(0).back() ^= 0xFFU;
    m_esc.answers.at(1).assign(ESC_ANSWER_SIZE, 0);
    start();
    turns(5);
    EXPECT_EQ(m_line.counts().at(0).wrongChecksum, 1U);
    EXPECT_EQ(m_line.counts().at(1).allZero, 1U);
    EXPECT_FALSE(m_line.reports().at(0).has_value());
    EXPECT_FALSE(m_line.reports().at(1).has_value());
}

TEST_F(EscReportLineTest, BytesBeforeTheFirstRequestAreThrownAway)
{
    start();
    const std::array<std::uint8_t, 7> noise{1, 2, 3, 4, 5, 6, 7};
    m_port.receive(noise);
    turns(5);
    EXPECT_EQ(dropped(), 0U);
    EXPECT_EQ(valid(), 4U);
}

TEST_F(EscReportLineTest, AnAnswerThatWrapsInTheRing)
{
    start();
    turns(60); // 600 bytes
    EXPECT_EQ(valid(), 59U);
    EXPECT_EQ(dropped(), 0U);
}

TEST_F(EscReportLineTest, AnAnswerHalfReceived)
{
    const std::vector<std::uint8_t> whole = m_esc.answers.at(0);
    m_esc.answers.at(0).resize(4);
    start();
    turns(2); // the second one judges the 4 bytes, and asks the output 1
    m_port.receive(std::span{whole}.subspan(4));
    turns(1);
    EXPECT_EQ(m_line.counts().at(0).wrongSize, 1U);
    EXPECT_EQ(m_line.counts().at(1).wrongSize, 1U);
    EXPECT_EQ(m_line.counts().at(0).lastWrongSize, 4U);
    EXPECT_EQ(m_line.counts().at(1).lastWrongSize, 16U);

    m_esc.answers.at(0) = whole;
    turns(8);
    EXPECT_EQ(dropped(), 2U);
    EXPECT_EQ(valid(), 8U);
    EXPECT_EQ(kept(), ESC_OUTPUTS);
}

TEST_F(EscReportLineTest, AnEscThatSendsByItself)
{
    answerThrice();
    start();
    turns(9);
    EXPECT_EQ(m_esc.requests, (Outputs{0, 1, 2, 3, 0, 1, 2, 3, 0}));
    EXPECT_EQ(valid(), 0U);
    EXPECT_EQ(dropped(), 8U);
    EXPECT_EQ(withWrongSizes(2, 30), ESC_OUTPUTS);
    EXPECT_EQ(kept(), 0U);
}

TEST_F(EscReportLineTest, AnEscThatNeverStops)
{
    for (auto &answer : m_esc.answers)
    {
        answer.assign(288, 0x55); // all that 115200 baud bring in 25 ms
    }
    start();
    turns(9);
    EXPECT_EQ(m_esc.requests, (Outputs{0, 1, 2, 3, 0, 1, 2, 3, 0}));
    EXPECT_EQ(valid(), 0U);
    EXPECT_EQ(dropped(), 8U); // none of them as NONE: they are all of a wrong size
    EXPECT_EQ(withWrongSizes(2, 288), ESC_OUTPUTS);
    EXPECT_EQ(kept(), 0U);
}

TEST_F(EscReportLineTest, NothingIsAskedOfALineNotStarted)
{
    m_port.startResult = uart::AbsUartPort::StartResult::BUSY;
    EXPECT_EQ(m_line.start(), EscReportLine::StartResult::NO_LINE);
    turns(3);
    EXPECT_TRUE(m_esc.requests.empty());
    EXPECT_EQ(m_line.counts().at(0).requests, 0U);
}

// NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace quadrille::esc
