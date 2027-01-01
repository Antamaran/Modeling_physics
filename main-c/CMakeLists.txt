cmake_minimum_required(VERSION 3.20)
project(PhysicsSimulation CXX)

set(CMAKE_CXX_STANDARD 20)

find_package(glfw3 CONFIG REQUIRED)
find_package(glad CONFIG REQUIRED)
find_package(glm CONFIG REQUIRED)

add_executable(
    physics_simulation
    src/main.cpp
    src/PhysicsObject.cpp
    src/Collisin.cpp
    src/BVH.cpp
)
target_link_libraries(
    physics_simulation
    PRIVATE
    glfw
    glad::glad
    glm::glm
)