#include "rc/linux/usb_transfers.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

namespace quadrille::rc
{
namespace
{

    /** @brief A tree as the one of /sys: a hub, a radio plugged into it, and its input device */
    // NOLINTNEXTLINE(readability-identifier-naming): a GoogleTest fixture is abstract until TEST_F
    class UsbTransfersTest : public ::testing::Test
    {
      protected:
        void SetUp() override
        {
            const std::string name =
                ::testing::UnitTest::GetInstance()->current_test_info()->name();
            m_root = std::filesystem::canonical(std::filesystem::temp_directory_path()) /
                     ("quadrille-usb-transfers-" + name);
            std::filesystem::remove_all(m_root);
            std::filesystem::create_directories(m_root / INPUT_DEVICE);
            std::filesystem::create_directories(m_root / "virtual/input/input9");
            write("usb3/urbnum", "417\n");
            write("usb3/3-7/urbnum", "984\n");
        }

        void TearDown() override
        {
            std::filesystem::remove_all(m_root);
        }

        /** @brief Write a file of the tree */
        void write(const std::string &file, const std::string &text) const
        {
            std::ofstream{m_root / file} << text;
        }

        static constexpr const char *INPUT_DEVICE = "usb3/3-7/3-7:1.0/input/input22";
        std::filesystem::path m_root;
    };

    TEST_F(UsbTransfersTest, TheNearestParentIsTheDevice)
    {
        // The hub counts its transfers too: its count is not the one of the radio.
        EXPECT_EQ(transfersFileOf(m_root / INPUT_DEVICE), m_root / "usb3/3-7/urbnum");
        EXPECT_EQ(transfersIn(m_root / "usb3/3-7/urbnum"), 984U);
    }

    TEST_F(UsbTransfersTest, TheLinkOfAnEventDeviceIsFollowed)
    {
        std::filesystem::create_directory_symlink(m_root / INPUT_DEVICE, m_root / "device");

        EXPECT_EQ(transfersFileOf(m_root / "device"), m_root / "usb3/3-7/urbnum");
    }

    TEST_F(UsbTransfersTest, ADeviceWithNoCount)
    {
        EXPECT_TRUE(transfersFileOf(m_root / "virtual/input/input9").empty());
        EXPECT_TRUE(transfersFileOf(m_root / "gone").empty());
    }

    TEST_F(UsbTransfersTest, AFileGoneOrNotANumber)
    {
        write("words", "none\n");

        EXPECT_FALSE(transfersIn(m_root / "gone").has_value());
        EXPECT_FALSE(transfersIn(m_root / "words").has_value());
        EXPECT_FALSE(transfersIn({}).has_value());
    }

} // namespace
} // namespace quadrille::rc
