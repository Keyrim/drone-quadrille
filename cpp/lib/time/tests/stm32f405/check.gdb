# Runs the check of the time on the flight controller board, and prints its results.
#
# With the board on the J-Link, from cpp/, after `cmake --build --preset stm32f405`:
#   JLinkGDBServerCLExe -device STM32F405RG -if SWD -speed 4000 -nogui -silent &
#   gdb-multiarch -batch -x lib/time/tests/stm32f405/check.gdb \
#       build/stm32f405/lib/time/time-board-check.elf
#
# Expected: done 1, nowBackwardSteps 0, nowOverflowSeen 1, timeoutDelay about 100000,
# periodicCalls 100, restartsInCall 5, selfStoppedCalls 3, slowCalls 5, slowMissedPeriods 1.

target remote localhost:2331
monitor reset
load
monitor reset
break '(anonymous namespace)::Check::onEnd'
continue
finish
print/d '(anonymous namespace)::checkResults'
delete
monitor go
disconnect
