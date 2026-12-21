# Runs the check of the timers on the flight controller board, and prints its results.
#
# With the board on the J-Link, from cpp/, after `cmake --build --preset stm32f405`:
#   JLinkGDBServerCLExe -device STM32F405RG -if SWD -speed 4000 -nogui -silent &
#   gdb-multiarch -batch -x lib/time/tests/stm32f405/check.gdb \
#       build/stm32f405/lib/time/time-board-check.elf
#
# Expected: done 1, nowSamples above 0, nowBackwardSteps 0, nowOverflowSeen 1, earlyCalls 0,
# maxLateUs under 100, periodicCalls 100, missedPeriods 0, pastDeadlineLateUs about 1000 (from
# 1000 to 1100: the timer due 1 ms into the call busy 2 ms), firstTimerDelayUs about 2000 (from
# 2000 to 2100). A thread that does not see the deadline passed once it arms the channel stalls
# the check for 71 minutes, until the channel matches again: gdb then waits at `continue`.
#
# gdb stops in setDone(), once every call is measured: TIM5 counts on while the core is held, so
# nothing reads the time after the stop. `finish` only lets it set done.

target remote localhost:2331
monitor reset
load
monitor reset
break '(anonymous namespace)::Check::setDone'
continue
finish
print/d '(anonymous namespace)::checkResults'
delete
monitor go
disconnect
