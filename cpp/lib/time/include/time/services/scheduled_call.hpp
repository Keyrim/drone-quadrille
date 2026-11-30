#pragma once

#include "time/types/clocks.hpp"

#include <cstdint>

namespace quadrille::time
{

class ClockService;

namespace detail
{

    /**
     * @brief A method of an object, called with no argument; no allocation
     */
    struct Callback
    {
        void *object{nullptr};         ///< The object whose method is called
        void (*call)(void *){nullptr}; ///< Calls the method on the object

        /** @brief Call the method */
        void operator()() const
        {
            call(object);
        }
    };

    /** @brief Gives the class of a method with no argument that returns nothing */
    template <auto Method>
    struct MethodClass;

    /** @brief Gives the class of a method with no argument that returns nothing */
    template <class TObject, void (TObject::*Method)()>
    struct MethodClass<Method>
    {
        using Type = TObject; ///< The class of the method
    };

    /**
     * @brief Make the callback of a method of an object
     * @param object The object; must outlive the callback
     * @return The callback
     */
    template <auto Method>
    Callback makeCallback(typename MethodClass<Method>::Type &object)
    {
        using Object = typename MethodClass<Method>::Type;
        return Callback{&object, [](void *target) { (static_cast<Object *>(target)->*Method)(); }};
    }

    /**
     * @brief A call armed on a clock, at a deadline; what Timeout and Timer share
     * @note Not copied nor moved: the clock service holds its address while it is armed.
     */
    class ScheduledCall
    {
      public:
        /** @brief Disarm the call */
        ~ScheduledCall();

        ScheduledCall(const ScheduledCall &) = delete;
        ScheduledCall(ScheduledCall &&) = delete;
        ScheduledCall &operator=(const ScheduledCall &) = delete;
        ScheduledCall &operator=(ScheduledCall &&) = delete;

      protected:
        /**
         * @brief Constructor; the call is not armed
         * @param service The clock service the call is armed on; must outlive the call
         * @param callback What is called at the deadline
         */
        ScheduledCall(ClockService &service, Callback callback);

        /**
         * @brief Arm the call, in place of its current deadline if armed
         * @param delay From now to the first deadline
         * @param period Between two deadlines; zero for a call made once
         */
        void arm(Duration delay, Duration period);

        /** @brief Disarm the call; nothing if it is not armed */
        void disarm();

        /**
         * @brief Test if the call is armed
         * @return True if armed
         */
        [[nodiscard]] bool isArmed() const;

        /**
         * @brief Get the number of periods missed since the call was armed
         * @return The number of deadlines skipped because the call came too late
         */
        [[nodiscard]] std::uint32_t missedPeriods() const;

      private:
        friend class quadrille::time::ClockService;

        ClockService &m_service;
        Callback m_callback;
        Duration m_deadline{};
        Duration m_period{};
        std::uint32_t m_missedPeriods{0};
        bool m_armed{false};
        ScheduledCall *m_next{nullptr};
    };

} // namespace detail

} // namespace quadrille::time
