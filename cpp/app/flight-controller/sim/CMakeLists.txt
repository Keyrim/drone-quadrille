quadrille_linux_executable(flight-controller-sim main.cpp)
target_link_libraries(flight-controller-sim PRIVATE quadrille-sim quadrille-time-linux quadrille-diag-linux)
