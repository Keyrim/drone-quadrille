#pragma once

#include "esc/models/esc_commands.hpp"
#include "esc/models/esc_report.hpp"
#include "esc/services/abs_esc_requester.hpp"
#include "esc/utilities/esc_answer_decoder.hpp"
#include "fake_uart_port.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::esc
{

/** @brief The bytes of the answer that gives a report, with their checksum */
inline std::vector<std::uint8_t> answerOf(const EscReport &report)
{
    constexpr unsigned BITS_PER_BYTE{8};
    constexpr unsigned LOW_BYTE{0xFF};
    std::vector<std::uint8_t> bytes;
    const auto push = [&bytes](float count) {
        const auto value = static_cast<std::uint16_t>(std::lround(count));
        bytes.push_back(static_cast<std::uint8_t>(value >> BITS_PER_BYTE));
        bytes.push_back(static_cast<std::uint8_t>(value & LOW_BYTE));
    };

    bytes.push_back(static_cast<std::uint8_t>(std::lround(report.temperature)));
    push(report.voltage * 100.0F);
    push(report.current * 100.0F);
    push(report.consumption);
    push(report.electricalSpeed / 100.0F);
    bytes.push_back(escChecksumOf(bytes));
    return bytes;
}

/** @brief An ESC for the tests: each request is answered at once in the port */
class AnsweringEsc final : public AbsEscRequester
{
  public:
    /**
     * @brief Makes an ESC that answers in a port
     * @param port The port; it must outlive the ESC
     */
    explicit AnsweringEsc(uart::FakeUartPort &port)
        : m_port(port)
    {
    }

    void request(std::size_t output) override
    {
        requests.push_back(output);
        m_port.receive(answers.at(output));
    }

    std::vector<std::size_t> requests; ///< The outputs asked, in order
    /** @brief The bytes each output answers; empty for no answer */
    std::array<std::vector<std::uint8_t>, ESC_OUTPUTS> answers;

  private:
    uart::FakeUartPort &m_port;
};

} // namespace quadrille::esc
