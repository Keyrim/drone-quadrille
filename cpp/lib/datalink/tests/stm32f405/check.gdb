# Runs the check of datalink on the flight controller board, and prints its results.
#
# With the board on the J-Link, from cpp/, after `cmake --build --preset stm32f405`:
#   JLinkGDBServerCLExe -device STM32F405RG -if SWD -speed 4000 -nogui -silent &
#   gdb-multiarch -batch -x lib/datalink/tests/stm32f405/check.gdb \
#       build/stm32f405/lib/datalink/datalink-board-check.elf
#
# It takes about 10 s. Expected (board_scenario.hpp): scenario.done 1, groundReceived 200,
# groundDuplicates 0, ackedReceived 50, ackedDuplicates 0, refusedFull 0, logReceived at least 1,
# backendLost at least 1 (the hop to the ground went down); relayDropped and drainMs are measured, with nothing
# expected; scenario.droneStackFree, gatewayStackLeftWords and groundStackLeftWords each at least
# 256, a quarter of the 1024 words of the stack of the object of a node, measured by its
# StackProbe; scenarioStackLeftWords at least 192, a quarter of its 768.

target remote localhost:2331
monitor reset
load
monitor reset
break '(anonymous namespace)::onEnd'
continue
finish
print/d '(anonymous namespace)::checkResults'
delete
monitor go
disconnect
