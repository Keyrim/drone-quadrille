#pragma once

namespace quadrille::time
{

/** @brief What a channel of the counter of the time wakes up when its compare value is reached */
class AbsCompareListener
{
  public:
    /** @brief Called in the interrupt of the counter, when the channel matches */
    virtual void onCompare() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsCompareListener() = default;
};

} // namespace quadrille::time
