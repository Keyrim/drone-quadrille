quadrille_stm32f405_executable(flight-controller-board main.cpp)
target_link_libraries(flight-controller-board PRIVATE quadrille-time-stm32f405 quadrille-diag-stm32f405)
