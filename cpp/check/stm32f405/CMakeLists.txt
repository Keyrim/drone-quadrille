# The test program of the flight controller board: runs its checks in a task, and logs each result
# over RTT (docs/process/build.md).
quadrille_stm32f405_executable(stm32f405-board-check main.cpp)
target_link_libraries(stm32f405-board-check
    PRIVATE datalink-stm32f405-check quadrille-time-stm32f405 quadrille-diag-stm32f405
)
