# Included by the CMakeLists.txt of cpp/, in its directory (it says why): paths start from here.
quadrille_esp32c3_executable(gateway ${CMAKE_CURRENT_LIST_DIR}/main.cpp)
target_link_libraries(gateway PRIVATE quadrille-time-esp32c3 quadrille-diag-esp32c3)
