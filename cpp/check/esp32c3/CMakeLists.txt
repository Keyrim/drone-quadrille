# Included by the CMakeLists.txt of cpp/, in its directory (it says why): paths start from here.
# The board check of the Wi-Fi module: runs the check of every library, one after the other.
quadrille_esp32c3_executable(esp32c3-board-check ${CMAKE_CURRENT_LIST_DIR}/main.cpp)
target_link_libraries(esp32c3-board-check
    PRIVATE time-esp32c3-check datalink-esp32c3-check wifi-esp32c3-check
)
