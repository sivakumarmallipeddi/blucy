cmake_minimum_required(VERSION 3.16)
project(blucy_gazebo_plugins)

# ============================
# C++ Standard
# ============================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ============================
# Compiler Options
# ============================
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -fPIC)
endif()

# ============================
# Build Directories
# ============================
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

# ============================
# Dependencies - Ignition Gazebo (Standalone, not ROS2)
# ============================

# Ignition Gazebo 6 (also known as Gazebo 6)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-math6 REQUIRED)

# Optional: Protobuf (if needed)
find_package(Protobuf QUIET)

message(STATUS "Found Ignition Gazebo ${ignition-gazebo6_VERSION}")
message(STATUS "Found Ignition Math ${ignition-math6_VERSION}")

# ============================
# Include Directories
# ============================
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${IGNITION_GAZEBO_INCLUDE_DIRS}
  ${IGNITION_MATH_INCLUDE_DIRS}
)

# ============================
# Plugin 1: ApplyBuoyancySystem
# ============================
add_library(libApplyBuoyancySystem SHARED
  src/physics/ApplyBuoyancySystem.cc
)

target_link_libraries(libApplyBuoyancySystem
  ignition-gazebo6::ignition-gazebo6
  ignition-math6::ignition-math6
)

target_include_directories(libApplyBuoyancySystem PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

set_target_properties(libApplyBuoyancySystem PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  PREFIX ""  # Remove "lib" prefix from output name
  SUFFIX ".so"
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}"
)

# ============================
# Plugin 2: ApplyHydrodynamicSystem
# ============================
add_library(libApplyHydrodynamicSystem SHARED
  src/physics/ApplyHydrodynamicSystem.cc
)

target_link_libraries(libApplyHydrodynamicSystem
  ignition-gazebo6::ignition-gazebo6
  ignition-math6::ignition-math6
)

target_include_directories(libApplyHydrodynamicSystem PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

set_target_properties(libApplyHydrodynamicSystem PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  PREFIX ""
  SUFFIX ".so"
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}"
)

# ============================
# Plugin 3: ApplyThrusterSystem
# ============================
add_library(libApplyThrusterSystem SHARED
  src/physics/ApplyThrusterSystem.cc
)

target_link_libraries(libApplyThrusterSystem
  ignition-gazebo6::ignition-gazebo6
  ignition-math6::ignition-math6
)

target_include_directories(libApplyThrusterSystem PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

set_target_properties(libApplyThrusterSystem PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  PREFIX ""
  SUFFIX ".so"
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}"
)

add_library(libDepthSystem SHARED src/sensors/DepthSystem.cc)
target_link_libraries(libDepthSystem
  ignition-gazebo6::ignition-gazebo6
  ignition-math6::ignition-math6
)
set_target_properties(libDepthSystem PROPERTIES PREFIX "" SUFFIX ".so")

add_library(libDvlSystem SHARED src/sensors/DvlSystem.cc)
target_link_libraries(libDvlSystem
  ignition-gazebo6::ignition-gazebo6
  ignition-math6::ignition-math6
)
set_target_properties(libDvlSystem PROPERTIES PREFIX "" SUFFIX ".so")

# ============================
# Installation
# ============================
install(TARGETS
  libApplyBuoyancySystem
  libApplyHydrodynamicSystem
  libApplyThrusterSystem
  libDepthSystem
  libDvlSystem
  LIBRARY DESTINATION lib
)

# ============================
# Build Summary
# ============================
message(STATUS "")
message(STATUS "===== Blucy Gazebo Plugins (Standalone) =====")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Library output: ${CMAKE_LIBRARY_OUTPUT_DIRECTORY}")
message(STATUS "")
message(STATUS "Plugins to build:")
message(STATUS "  - libApplyBuoyancySystem.so")
message(STATUS "  - libApplyHydrodynamicSystem.so")
message(STATUS "  - libApplyThrusterSystem.so")
message(STATUS "  - libDepthSystem.so")
message(STATUS "  - libDvlSystem.so")
message(STATUS "")
message(STATUS "To build:")
message(STATUS "  mkdir -p build && cd build")
message(STATUS "  cmake ..")
message(STATUS "  make -j$(nproc)")
message(STATUS "")
message(STATUS "Libraries will be in: build/lib/")
message(STATUS "============================================")
