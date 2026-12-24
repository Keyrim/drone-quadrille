#include "sim/utilities/describe.hpp"

#include "sim/types/link_state.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <set>
#include <string_view>

namespace quadrille::sim
{
namespace
{

    TEST(DescribeTest, EachStateHasItsSentence)
    {
        constexpr auto LAST = static_cast<std::uint8_t>(LinkState::GAZEBO_GONE);
        std::set<std::string_view> sentences;
        for (std::uint8_t state = 0; state <= LAST; ++state)
        {
            const std::string_view sentence = describe(static_cast<LinkState>(state));
            EXPECT_FALSE(sentence.empty()) << int{state};
            EXPECT_TRUE(sentences.insert(sentence).second) << sentence;
        }
    }

} // namespace
} // namespace quadrille::sim
