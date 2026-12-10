#include "datalink/constants/datalink_constants.hpp"
#include "datalink/services/datagram_packer.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/datagram_frame.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::datalink
{
namespace
{

    constexpr Neighbour NEIGHBOUR_A = 0xA;
    constexpr Neighbour NEIGHBOUR_B = 0xB;
    constexpr std::uint8_t FORMAT = framing::DATAGRAM_FORMAT;
    constexpr std::uint8_t OLD_FORMAT = 0x08;
    constexpr std::size_t FIVE_BLOCKS = 5;
    constexpr std::size_t ABOVE_FIVE_BLOCKS_SIZE = 1400;

    using Bytes = std::vector<std::uint8_t>;

    // Cuts a datagram; returns the verdict and gives the blocks it called with.
    bool cut(const Bytes &datagram, std::vector<Bytes> &blocks)
    {
        return framing::cutDatagram(datagram, [&blocks](std::span<const std::uint8_t> block) {
            blocks.emplace_back(block.begin(), block.end());
        });
    }

    // Asserts a datagram is refused with no call.
    void expectRefused(const Bytes &datagram)
    {
        std::vector<Bytes> blocks;
        EXPECT_FALSE(cut(datagram, blocks));
        EXPECT_TRUE(blocks.empty());
    }

    TEST(DatagramFrame, TwoBlocksPackedAreCutInOrder)
    {
        DatagramPacker packer(UDP_DATAGRAM_SIZE);
        const Bytes first{1, 2, 3};
        const Bytes second{4};
        packer.append(NEIGHBOUR_A, first);
        packer.append(NEIGHBOUR_A, second);

        EXPECT_EQ(packer.blocks(), 2U);
        EXPECT_EQ(packer.destination(), NEIGHBOUR_A);
        const auto bytes = packer.bytes();
        EXPECT_EQ(Bytes(bytes.begin(), bytes.end()), (Bytes{FORMAT, 3, 1, 2, 3, 1, 4}));

        std::vector<Bytes> blocks;
        EXPECT_TRUE(cut(Bytes(bytes.begin(), bytes.end()), blocks));
        ASSERT_EQ(blocks.size(), 2U);
        EXPECT_EQ(blocks[0], first);
        EXPECT_EQ(blocks[1], second);
    }

    TEST(DatagramFrame, ABlockOfTheLargestSizeFitsInOneBlockDatagram)
    {
        DatagramPacker packer(ONE_BLOCK_DATAGRAM_SIZE);
        const Bytes block(BLOCK_SIZE, 0x55);
        ASSERT_TRUE(packer.fits(NEIGHBOUR_A, BLOCK_SIZE));
        packer.append(NEIGHBOUR_A, block);

        EXPECT_FALSE(packer.fits(NEIGHBOUR_A, 1));
        EXPECT_EQ(packer.bytes().size(), ONE_BLOCK_DATAGRAM_SIZE);
    }

    TEST(DatagramFrame, TwoSmallBlocksDoNotShareAOneBlockDatagram)
    {
        DatagramPacker packer(ONE_BLOCK_DATAGRAM_SIZE);
        ASSERT_TRUE(packer.fits(NEIGHBOUR_A, 1));
        packer.append(NEIGHBOUR_A, Bytes{1});

        // One block per datagram, whatever its size, though the bytes would have room.
        EXPECT_FALSE(packer.fits(NEIGHBOUR_A, 1));
    }

    TEST(DatagramFrame, TwoSmallBlocksShareADatagramOfOneByteMore)
    {
        DatagramPacker packer(ONE_BLOCK_DATAGRAM_SIZE + 1);
        packer.append(NEIGHBOUR_A, Bytes{1});

        // Any other size packs by bytes.
        EXPECT_TRUE(packer.fits(NEIGHBOUR_A, 1));
    }

    TEST(DatagramFrame, AnotherNeighbourDoesNotFit)
    {
        DatagramPacker packer(UDP_DATAGRAM_SIZE);
        packer.append(NEIGHBOUR_A, Bytes{1});

        EXPECT_FALSE(packer.fits(NEIGHBOUR_B, 1));
        EXPECT_TRUE(packer.fits(NEIGHBOUR_A, 1));
    }

    TEST(DatagramFrame, TheDatagramIsFullAtItsSize)
    {
        DatagramPacker packer(UDP_DATAGRAM_SIZE);
        const Bytes block(BLOCK_SIZE, 0x11);
        for (std::size_t i = 0; i < FIVE_BLOCKS; ++i)
        {
            ASSERT_TRUE(packer.fits(NEIGHBOUR_A, BLOCK_SIZE));
            packer.append(NEIGHBOUR_A, block);
        }

        EXPECT_EQ(packer.bytes().size(), 1 + (FIVE_BLOCKS * (BLOCK_SIZE + 1)));
        EXPECT_FALSE(packer.fits(NEIGHBOUR_A, BLOCK_SIZE));
        EXPECT_LE(packer.bytes().size(), ABOVE_FIVE_BLOCKS_SIZE);
    }

    TEST(DatagramFrame, ClearEmptiesThePacker)
    {
        DatagramPacker packer(UDP_DATAGRAM_SIZE);
        packer.append(NEIGHBOUR_A, Bytes{1});
        packer.clear();

        EXPECT_TRUE(packer.empty());
        EXPECT_TRUE(packer.bytes().empty());
        EXPECT_TRUE(packer.fits(NEIGHBOUR_B, 1));
    }

    TEST(DatagramFrame, ADatagramOfAnotherFormatIsRefused)
    {
        expectRefused({OLD_FORMAT, 2, 0, 0, 0, 1});
        expectRefused({OLD_FORMAT, 1, 1});
    }

    TEST(DatagramFrame, AZeroLengthIsRefused)
    {
        expectRefused({FORMAT, 0});
        expectRefused({FORMAT, 1, 1, 0});
    }

    TEST(DatagramFrame, ALengthPastABlockIsRefused)
    {
        Bytes datagram{FORMAT, static_cast<std::uint8_t>(BLOCK_SIZE + 1)};
        datagram.resize(datagram.size() + BLOCK_SIZE + 1, 0);
        expectRefused(datagram);
    }

    TEST(DatagramFrame, ACutBlockIsRefused)
    {
        expectRefused({FORMAT, 3, 1, 2, 3, 2, 4});
    }

    TEST(DatagramFrame, TheFormatByteAloneIsRefused)
    {
        expectRefused({FORMAT});
    }

    TEST(DatagramFrame, AnEmptyDatagramIsRefused)
    {
        expectRefused({});
    }

} // namespace
} // namespace quadrille::datalink
