#include "attitude/services/error_covariance.hpp"

#include <gtest/gtest.h>

#include <cstddef>

namespace quadrille::attitude
{
namespace
{

    using Matrix = ErrorCovariance::Matrix;
    using Row = ErrorCovariance::Row;

    constexpr float NEAR = 1e-6F;
    constexpr std::size_t SIZE = ErrorCovariance::SIZE;

    /** @brief The matrix that leaves the errors as they are */
    Matrix identity()
    {
        Matrix matrix{};
        for (std::size_t k = 0; k < SIZE; ++k)
        {
            matrix[k][k] = 1.0F;
        }
        return matrix;
    }

    /** @brief Whether a matrix is its own transpose, to the last bit */
    bool isSymmetric(const Matrix &matrix)
    {
        for (std::size_t i = 0; i < SIZE; ++i)
        {
            for (std::size_t j = 0; j < i; ++j)
            {
                if (matrix[i][j] != matrix[j][i])
                {
                    return false;
                }
            }
        }
        return true;
    }

    // NOLINTBEGIN(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers): the variances
    // and what they become are the cases themselves

    TEST(ErrorCovarianceTest, StartsWithNoErrorTiedToAnother)
    {
        ErrorCovariance covariance;
        covariance.reset({1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F, 7.0F, 8.0F, 9.0F});

        for (std::size_t i = 0; i < SIZE; ++i)
        {
            for (std::size_t j = 0; j < SIZE; ++j)
            {
                const float expected = i == j ? static_cast<float>(i + 1) : 0.0F;
                EXPECT_EQ(covariance.matrix()[i][j], expected) << i << ' ' << j;
            }
        }
    }

    TEST(ErrorCovarianceTest, AMeasureTakesItsShare)
    {
        ErrorCovariance covariance;
        covariance.reset({4.0F, 9.0F});

        const Row gain = covariance.take({1.0F}, 1.0F);

        EXPECT_NEAR(gain[0], 0.8F, NEAR);
        EXPECT_NEAR(gain[1], 0.0F, NEAR);
        EXPECT_NEAR(covariance.matrix()[0][0], 0.8F, NEAR);
        // What was not measured, and is not tied to it, is as before.
        EXPECT_NEAR(covariance.matrix()[1][1], 9.0F, NEAR);
    }

    TEST(ErrorCovarianceTest, AMeasureOfTwoErrorsTiesThem)
    {
        ErrorCovariance covariance;
        covariance.reset({1.0F, 1.0F});

        // Their sum is known: what one has more, the other has less.
        const Row gain = covariance.take({1.0F, 1.0F}, 2.0F);

        EXPECT_NEAR(gain[0], 0.25F, NEAR);
        EXPECT_NEAR(gain[1], 0.25F, NEAR);
        EXPECT_NEAR(covariance.matrix()[0][0], 0.75F, NEAR);
        EXPECT_NEAR(covariance.matrix()[1][1], 0.75F, NEAR);
        EXPECT_NEAR(covariance.matrix()[0][1], -0.25F, NEAR);
    }

    TEST(ErrorCovarianceTest, TimeAddsTheGrowth)
    {
        ErrorCovariance covariance;
        covariance.reset({1.0F, 2.0F});

        covariance.move(identity(), {0.5F, 0.0F, 0.25F});

        EXPECT_NEAR(covariance.matrix()[0][0], 1.5F, NEAR);
        EXPECT_NEAR(covariance.matrix()[1][1], 2.0F, NEAR);
        EXPECT_NEAR(covariance.matrix()[2][2], 0.25F, NEAR);
        EXPECT_NEAR(covariance.matrix()[0][1], 0.0F, NEAR);
    }

    TEST(ErrorCovarianceTest, AnErrorThatFeedsAnotherIsTiedToIt)
    {
        ErrorCovariance covariance;
        covariance.reset({1.0F, 0.0F, 0.0F, 4.0F});
        Matrix transition = identity();
        transition[0][3] = 0.01F;

        covariance.move(transition, {});

        EXPECT_NEAR(covariance.matrix()[0][0], 1.0004F, NEAR);
        EXPECT_NEAR(covariance.matrix()[0][3], 0.04F, NEAR);
        EXPECT_NEAR(covariance.matrix()[3][0], 0.04F, NEAR);
        EXPECT_NEAR(covariance.matrix()[3][3], 4.0F, NEAR);
    }

    TEST(ErrorCovarianceTest, StaysItsOwnTranspose)
    {
        ErrorCovariance covariance;
        covariance.reset({0.3F, 0.7F, 1.1F, 0.2F, 0.9F, 0.4F, 1.3F, 0.6F, 0.8F});
        Matrix transition = identity();
        for (std::size_t i = 0; i < SIZE; ++i)
        {
            for (std::size_t j = 0; j < SIZE; ++j)
            {
                transition[i][j] += 0.01F * static_cast<float>((3 * i) + j) / 7.0F;
            }
        }

        for (std::size_t k = 0; k < 100; ++k)
        {
            covariance.move(transition, {0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F, 0.1F});
            Row seen{};
            seen[k % SIZE] = 1.0F;
            seen[(k + 4) % SIZE] = 0.3F;
            static_cast<void>(covariance.take(seen, 0.1F));

            ASSERT_TRUE(isSymmetric(covariance.matrix())) << k;
        }
    }

    // NOLINTEND(readability-magic-numbers, cppcoreguidelines-avoid-magic-numbers)

} // namespace
} // namespace quadrille::attitude
