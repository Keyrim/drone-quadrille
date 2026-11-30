# Local sandbox, not committed (.git/info/exclude): a program to try the time on Gazebo.
# lockstep/ is a Gazebo plugin, built on its own (see lockstep/CMakeLists.txt).
quadrille_linux_executable(sandbox main.cpp lockstep_driver.cpp)
target_link_libraries(sandbox PRIVATE quadrille-sim quadrille-time-linux)
