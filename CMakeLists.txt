cmake_minimum_required(VERSION 3.16)
project(KinematicsSimulator VERSION 1.0.0 LANGUAGES CXX)

# ── Compiler settings ──────────────────────────────────────────────────────────
set(CMAKE_CXX_STANDARD          17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS        OFF)

# ── Build type ─────────────────────────────────────────────────────────────────
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# ── Compiler flags ─────────────────────────────────────────────────────────────
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
set(CMAKE_CXX_FLAGS_DEBUG   "-g -O0 -Wall -Wextra -Wpedantic")

# ── Source files ───────────────────────────────────────────────────────────────
set(SOURCES
    src/main.cpp
    src/RoboticArm.cpp
    src/Visualizer.cpp
)

set(HEADERS
    include/Vector3.h
    include/Matrix4x4.h
    include/DHParams.h
    include/RoboticArm.h
    include/Visualizer.h
)

# ── Target ─────────────────────────────────────────────────────────────────────
add_executable(kinematics_sim ${SOURCES} ${HEADERS})

target_include_directories(kinematics_sim PRIVATE include)

# ── Math library (Linux) ───────────────────────────────────────────────────────
target_link_libraries(kinematics_sim PRIVATE m)

# ── Installation ───────────────────────────────────────────────────────────────
install(TARGETS kinematics_sim DESTINATION bin)
