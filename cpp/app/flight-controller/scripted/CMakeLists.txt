# The simulated drone of flight-controller-sim, flown by a file of stick moves.
quadrille_linux_executable(flight-controller-scripted main.cpp scripted_pilot.cpp)
target_link_libraries(flight-controller-scripted PRIVATE flight-controller-sim-body quadrille-rc-linux)
