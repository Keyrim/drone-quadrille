# The test programs of the laptop, built with every target of the linux preset and run by hand
# (docs/process/tests.md).

# One node of datalink over UDP on the port of the discovery, which tells the nodes it finds.
quadrille_linux_executable(discovery-check discovery_check.cpp)
target_link_libraries(discovery-check PRIVATE
    quadrille-time-linux quadrille-diag-linux quadrille-datalink-linux)
target_compile_definitions(discovery-check
    PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})

# The ground end of the speed test of the whole link, on the path of speed_test_settings.hpp.
quadrille_linux_executable(ground-speed-check ground_speed_check_main.cpp)
target_link_libraries(ground-speed-check PRIVATE datalink-linux-check)
target_compile_definitions(ground-speed-check
    PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})
