#pragma once

#include <array>
#include <cstddef>

namespace quadrille::attitude
{

/**
 * @brief How sure KalmanFilter is of what it knows: the covariance of its nine errors, those of the
 *        orientation, of the offset of the gyroscope and of the speed, three each, in the axes of
 *        the drone
 * @note It holds its size in itself, and no matrix is inverted: each measure is taken on its own.
 */
class ErrorCovariance
{
  public:
    /** @brief The errors */
    static constexpr std::size_t SIZE = 9;

    // The place of the first of the three errors of each kind.
    static constexpr std::size_t ORIENTATION = 0; ///< A turn, in radians
    static constexpr std::size_t OFFSET = 3;      ///< In rad/s
    static constexpr std::size_t SPEED = 6;       ///< In m/s

    /** @brief A value for each error */
    using Row = std::array<float, SIZE>;

    /** @brief A value for each error and each error */
    using Matrix = std::array<Row, SIZE>;

  public:
    /**
     * @brief Start with errors that are not tied to each other
     * @param variances The variance of each one: the square of how far off it may be
     */
    void reset(const Row &variances);

    /**
     * @brief Follow the errors for a time
     * @param transition What each error becomes, a row each, from those before: the identity when
     *        nothing moves
     * @param growth What the time adds to the variance of each one
     */
    void move(const Matrix &transition, const Row &growth);

    /**
     * @brief Take a measure: the errors are then surer
     * @param seen How much of each error the measure sees
     * @param variance That of the measure, more than 0
     * @return The gain: how much of what the measure says is taken by each error
     */
    [[nodiscard]] Row take(const Row &seen, float variance);

    /** @return The covariance, which is its own transpose */
    [[nodiscard]] const Matrix &matrix() const;

  private:
    Matrix m_matrix{};
};

} // namespace quadrille::attitude
