#include "attitude/services/error_covariance.hpp"

#include <cstddef>
#include <numeric>

namespace quadrille::attitude
{

namespace
{

    using Row = ErrorCovariance::Row;

    /** @brief The sum of the products of two rows, one by one */
    float product(const Row &a, const Row &b)
    {
        return std::inner_product(a.begin(), a.end(), b.begin(), 0.0F);
    }

} // namespace

void ErrorCovariance::reset(const Row &variances)
{
    m_matrix = {};
    for (std::size_t k = 0; k < SIZE; ++k)
    {
        m_matrix[k][k] = variances[k];
    }
}

void ErrorCovariance::move(const Matrix &transition, const Row &growth)
{
    // F P Ft: F P first; P being its own transpose, a column of it is a row.
    Matrix moved{};
    for (std::size_t i = 0; i < SIZE; ++i)
    {
        for (std::size_t j = 0; j < SIZE; ++j)
        {
            moved[i][j] = product(transition[i], m_matrix[j]);
        }
    }
    // One half only, then its reflection: the rounding cannot make the two differ.
    for (std::size_t i = 0; i < SIZE; ++i)
    {
        for (std::size_t j = 0; j <= i; ++j)
        {
            m_matrix[i][j] = product(moved[i], transition[j]);
            m_matrix[j][i] = m_matrix[i][j];
        }
        m_matrix[i][i] += growth[i];
    }
}

Row ErrorCovariance::take(const Row &seen, float variance)
{
    Row tied{};
    for (std::size_t k = 0; k < SIZE; ++k)
    {
        tied[k] = product(m_matrix[k], seen);
    }
    const float whole = product(seen, tied) + variance;
    Row gain{};
    for (std::size_t i = 0; i < SIZE; ++i)
    {
        gain[i] = tied[i] / whole;
        for (std::size_t j = 0; j <= i; ++j)
        {
            m_matrix[i][j] -= gain[i] * tied[j];
            m_matrix[j][i] = m_matrix[i][j];
        }
    }
    return gain;
}

const ErrorCovariance::Matrix &ErrorCovariance::matrix() const
{
    return m_matrix;
}

} // namespace quadrille::attitude
