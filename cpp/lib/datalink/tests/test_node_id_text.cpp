#include "datalink/types/node_id_text.hpp"

#include <gtest/gtest.h>

namespace quadrille::datalink
{
namespace
{

    TEST(NodeIdText, WritesSixteenLowercaseDigits)
    {
        EXPECT_EQ(NodeIdText{0x0123456789abcdefULL}.text(), "0123456789abcdef");
        EXPECT_EQ(NodeIdText{0xFFFFFFFFFFFFFFFFULL}.text(), "ffffffffffffffff");
    }

    TEST(NodeIdText, PadsWithZerosOnTheLeft)
    {
        EXPECT_EQ(NodeIdText{0}.text(), "0000000000000000");
        EXPECT_EQ(NodeIdText{0xa}.text(), "000000000000000a");
    }

} // namespace
} // namespace quadrille::datalink
