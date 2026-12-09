#pragma once

#include "datalink/types/node_id.hpp"

#include <array>
#include <cstddef>
#include <string_view>

namespace quadrille::datalink
{

/**
 * @brief An identity written in 16 lowercase hexadecimal digits, as the logs write it
 * @note Holds its digits: no allocation. Its text() is valid as long as the object lives, so
 *       `log << NodeIdText{id}.text()` is safe.
 */
class NodeIdText
{
  public:
    /** @brief The digits of an identity */
    static constexpr std::size_t DIGITS = 16;

    /**
     * @brief Constructor
     * @param id The identity to write
     */
    explicit constexpr NodeIdText(NodeId id)
    {
        constexpr std::string_view hexDigits{"0123456789abcdef"};
        constexpr unsigned digitBits = 4;
        constexpr NodeId digitMask = 0xF;
        for (std::size_t i = DIGITS; i > 0; --i)
        {
            m_text[i - 1] = hexDigits[id & digitMask];
            id >>= digitBits;
        }
    }

    /**
     * @brief Get the digits
     * @return The 16 digits, zero-padded on the left
     */
    [[nodiscard]] constexpr std::string_view text() const
    {
        return {m_text.data(), m_text.size()};
    }

  private:
    std::array<char, DIGITS> m_text{};
};

} // namespace quadrille::datalink
