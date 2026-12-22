#pragma once

namespace quadrille::sim
{

/** @brief A queue of messages that the step of the simulation empties, whatever their type */
class AbsStepQueue
{
  public:
    /**
     * @brief Handle the messages one at a time, until none waits, those posted meanwhile included
     * @note From the thread of the step only.
     * @return Whether there was one
     */
    virtual bool runUntilIdle() = 0;

  protected:
    /** @brief Not destroyed through this interface */
    ~AbsStepQueue() = default;
};

} // namespace quadrille::sim
