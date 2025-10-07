cmake_minimum_required(VERSION 3.10)
project(SBotV3Sim)

set(CMAKE_CXX_STANDARD 17)

# MuJoCo and GLFW paths
# Change these if installed somewhere else
set(MUJOCO_DIR "/usr/local/mujoco")  # Adjust to your installation
set(GLFW_DIR "/usr/local")           # GLFW installation

# Include directories
include_directories(
    ${MUJOCO_DIR}/include
    ${GLFW_DIR}/include
    .  # For local headers like sbot_controller.h
)

# Library directories
link_directories(
    ${MUJOCO_DIR}/lib
    ${GLFW_DIR}/lib
)

# Executable
add_executable(sbot_v3_sim main.cpp)

# Link libraries
target_link_libraries(sbot_v3_sim
    mujoco
    glfw
    GL
    m
)

# Add compiler flags for better debugging and optimization
set(CMAKE_CXX_FLAGS_DEBUG "-g -O0 -Wall -Wextra")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")