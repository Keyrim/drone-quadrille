#pragma once

namespace quadrille::worker
{

/** @brief What a worker calls in its task, once woken up */
class AbsWorkerListener
{
  public:
    /**
     * @brief Called by the worker, in its task, after one or more wake-ups
     * @note Never twice at once.
     */
    virtual void onWakeUp() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsWorkerListener() = default;
};

} // namespace quadrille::worker
