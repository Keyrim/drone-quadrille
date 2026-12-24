#include "gazebo/pressure_at.hpp"

#include <gtest/gtest.h>

namespace quadrille::sim
{
namespace
{

    TEST(PressureAtTest, IsTheStandardAtmosphere)
    {
        EXPECT_DOUBLE_EQ(pressureAt(0.0), 101325.0);
        EXPECT_NEAR(pressureAt(0.055), 101324.3, 0.1);
        // 89874.6 Pa is that of the geopotential altitude of 1000 m, 16 cm higher.
        EXPECT_NEAR(pressureAt(1000.0), 89876.3, 0.1);
    }

} // namespace
} // namespace quadrille::sim
