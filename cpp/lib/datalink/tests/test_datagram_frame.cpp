#include "datalink/constants/datalink_constants.hpp"
#include "datalink/services/datagram_packer.hpp"
#include "datalink/types/neighbour.hpp"
#include "datalink/utilities/datagram_frame.hpp"

#include <gtest/gtest.h>

#include <array>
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
    constexpr std::size_t FIVE_FRAMES = 5;
    constexpr std::size_t ABOVE_FIVE_FRAMES_SIZE = 1400;

    using Bytes = std::vector<std::uint8_t>;

    // Cuts a datagram; returns the verdict and gives the frames it called with.
    framing::CutResult cut(const Bytes &datagram, std::vector<Bytes> &frames)
    {
        return framing::cutDatagram(datagram, [&frames](std::span<const std::uint8_t> frame) {
            frames.emplace_back(frame.begin(), frame.end());
        });
    }

    // Asserts a datagram is refused for a reason, with no call.
    void expectRefused(const Bytes &datagram,
                       framing::CutResult reason = framing::CutResult::MALFORMED)
    {
        std::vector<Bytes> frames;
        EXPECT_EQ(cut(datagram, frames), reason);
        EXPECT_TRUE(frames.empty());
    }

    TEST(DatagramFrame, TwoFramesPackedAreCutInOrder)
    {
        DatagramPacker packer(UDP_DATAGRAM_SIZE);
        const Bytes first{1, 2, 3};
        const Bytes second{4};
        packer.append(NEIGHBOUR_A, first);
        packer.append(NEIGHBOUR_A, second);

        EXPECT_EQ(packer.frames(), 2U);
        EXPECT_EQ(packer.destination(), NEIGHBOUR_A);
        const auto bytes = packer.bytes();
        EXPECT_EQ(Bytes(bytes.begin(), bytes.end()), (Bytes{FORMAT, 3, 1, 2, 3, 1, 4}));

        std::vector<Bytes> frames;
        EXPECT_EQ(cut(Bytes(bytes.begin(), bytes.end()), frames), framing::CutResult::OK);
        ASSERT_EQ(frames.size(), 2U);
        EXPECT_EQ(frames[0], first);
        EXPECT_EQ(frames[1], second);
    }

    TEST(DatagramFrame, AFrameOfTheLargestSizeFitsInOneFrameDatagram)
    {
        DatagramPacker packer(ONE_FRAME_DATAGRAM_SIZE);
        const Bytes frame(FRAME_SIZE, 0x55);
        ASSERT_TRUE(packer.fits(NEIGHBOUR_A, FRAME_SIZE));
        packer.append(NEIGHBOUR_A, frame);

        EXPECT_FALSE(packer.fits(NEIGHBOUR_A, 1));
        EXPECT_EQ(packer.bytes().size(), ONE_FRAME_DATAGRAM_SIZE);
    }

    TEST(DatagramFrame, TwoSmallFramesDoNotShareAOneFrameDatagram)
    {
        DatagramPacker packer(ONE_FRAME_DATAGRAM_SIZE);
        ASSERT_TRUE(packer.fits(NEIGHBOUR_A, 1));
        packer.append(NEIGHBOUR_A, Bytes{1});

        // One frame per datagram, whatever its size, though the bytes would have room.
        EXPECT_FALSE(packer.fits(NEIGHBOUR_A, 1));
    }

    TEST(DatagramFrame, TwoSmallFramesShareADatagramOfOneByteMore)
    {
        DatagramPacker packer(ONE_FRAME_DATAGRAM_SIZE + 1);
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
        const Bytes frame(FRAME_SIZE, 0x11);
        for (std::size_t i = 0; i < FIVE_FRAMES; ++i)
        {
            ASSERT_TRUE(packer.fits(NEIGHBOUR_A, FRAME_SIZE));
            packer.append(NEIGHBOUR_A, frame);
        }

        EXPECT_EQ(packer.bytes().size(), 1 + (FIVE_FRAMES * (FRAME_SIZE + 1)));
        EXPECT_FALSE(packer.fits(NEIGHBOUR_A, FRAME_SIZE));
        EXPECT_LE(packer.bytes().size(), ABOVE_FIVE_FRAMES_SIZE);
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
        expectRefused({OLD_FORMAT, 2, 0, 0, 0, 1}, framing::CutResult::WRONG_FORMAT);
        expectRefused({OLD_FORMAT, 1, 1}, framing::CutResult::WRONG_FORMAT);
    }

    TEST(DatagramFrame, AZeroLengthIsRefused)
    {
        expectRefused({FORMAT, 0});
        expectRefused({FORMAT, 1, 1, 0});
    }

    TEST(DatagramFrame, ALengthPastAFrameIsRefused)
    {
        Bytes datagram{FORMAT, static_cast<std::uint8_t>(FRAME_SIZE + 1)};
        datagram.resize(datagram.size() + FRAME_SIZE + 1, 0);
        expectRefused(datagram);
    }

    TEST(DatagramFrame, ACutFrameIsRefused)
    {
        expectRefused({FORMAT, 3, 1, 2, 3, 2, 4});
    }

    TEST(DatagramFrame, TheFormatByteAloneIsRefused)
    {
        expectRefused({FORMAT});
    }

    TEST(DatagramFrame, ADatagramOfOneFrameIsWrittenAndCut)
    {
        std::array<std::uint8_t, ONE_FRAME_DATAGRAM_SIZE> storage{};
        const Bytes frame{9, 8, 7};
        const auto datagram = framing::datagramOfOne(frame, storage);

        EXPECT_EQ(Bytes(datagram.begin(), datagram.end()), (Bytes{FORMAT, 3, 9, 8, 7}));

        const Bytes largest(FRAME_SIZE, 0x66);
        const auto full = framing::datagramOfOne(largest, storage);
        EXPECT_EQ(full.size(), ONE_FRAME_DATAGRAM_SIZE);
        std::vector<Bytes> frames;
        EXPECT_EQ(cut(Bytes(full.begin(), full.end()), frames), framing::CutResult::OK);
        ASSERT_EQ(frames.size(), 1U);
        EXPECT_EQ(frames[0], largest);
    }

#ifdef NDEBUG
    // With the assert of the constructor on, a size out of range stops the test at once: it runs
    // where the asserts are off.
    TEST(DatagramFrame, APackerSizeOutOfRangeIsClamped)
    {
        // Past UDP_DATAGRAM_SIZE the buffer would overflow: the size is brought back to it.
        DatagramPacker large(UDP_DATAGRAM_SIZE + 1000);
        const Bytes frame(FRAME_SIZE, 0x22);
        std::size_t appended = 0;
        while (large.fits(NEIGHBOUR_A, FRAME_SIZE))
        {
            large.append(NEIGHBOUR_A, frame);
            ++appended;
        }
        EXPECT_LE(large.bytes().size(), UDP_DATAGRAM_SIZE);
        EXPECT_EQ(appended, FIVE_FRAMES);

        // Under one frame, a frame would not fit: the size is brought up to it.
        DatagramPacker small(1);
        EXPECT_TRUE(small.fits(NEIGHBOUR_A, FRAME_SIZE));
    }
#endif

    TEST(DatagramFrame, AnEmptyDatagramIsRefused)
    {
        expectRefused({});
    }

} // namespace
} // namespace quadrille::datalink
