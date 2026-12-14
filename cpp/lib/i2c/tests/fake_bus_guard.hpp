#pragma once

#include "i2c/services/abs_bus_guard.hpp"

#include <cstddef>
#include <cstdint>

namespace quadrille::i2c
{

/** @brief A critical section for the tests: says when it is held, and counts its calls */
class FakeBusGuard : public AbsBusGuard
{
  public:
    [[nodiscard]] std::uint32_t enter() override
    {
        ++m_enters;
        m_held = true;
        return 0;
    }

    void exit(std::uint32_t /*previous*/) override
    {
        ++m_exits;
        m_held = false;
    }

    /** @brief Whether the section is held now */
    [[nodiscard]] bool held() const
    {
        return m_held;
    }

    /** @brief The calls of enter() so far */
    [[nodiscard]] std::size_t enters() const
    {
        return m_enters;
    }

    /** @brief The calls of exit() so far */
    [[nodiscard]] std::size_t exits() const
    {
        return m_exits;
    }

  private:
    bool m_held{false};
    std::size_t m_enters{0};
    std::size_t m_exits{0};
};

} // namespace quadrille::i2c
