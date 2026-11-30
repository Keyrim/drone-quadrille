# Sandbox: a Gazebo system plugin that steps the world in lockstep with the drone(s).
# Built on its own:  cmake -S app/sandbox/lockstep -B build/lockstep -G Ninja && cmake --build build/lockstep
cmake_minimum_required(VERSION 3.25)
project(quadrille-lockstep-plugin CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
find_package(gz-sim REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)
add_library(QuadrilleLockstep SHARED lockstep_system.cpp)
target_link_libraries(QuadrilleLockstep PRIVATE
    gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport gz-msgs::gz-msgs)
