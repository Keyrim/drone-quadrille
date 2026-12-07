#include "datalink/linux/random_number.hpp"

#include <gtest/gtest.h>

namespace quadrille::datalink
{
namespace
{

    TEST(RandomNumber, TwoDrawsDiffer)
    {
        EXPECT_NE(drawRandomNumber(), drawRandomNumber());
    }

} // namespace
} // namespace quadrille::datalink
