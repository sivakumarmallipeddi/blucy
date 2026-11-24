cmake_minimum_required(VERSION 3.16)
project(blucy_altimeter_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ignition-transport11 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(MOSQUITTO REQUIRED IMPORTED_TARGET libmosquitto)

add_library(firmware_clock firmware_clock.cc)
target_link_libraries(firmware_clock PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(firmware_clock PRIVATE -Wall -Wextra -Wpedantic)

add_library(altimeter_message altimeter_message.cc)
target_link_libraries(altimeter_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(altimeter_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(altimeter_bridge altimeter_bridge.cc)
target_link_libraries(altimeter_bridge PRIVATE altimeter_message firmware_clock PkgConfig::MOSQUITTO)
target_compile_options(altimeter_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_library(orientation_message orientation_message.cc)
target_link_libraries(orientation_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(orientation_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(orientation_bridge orientation_bridge.cc)
target_link_libraries(orientation_bridge PRIVATE orientation_message firmware_clock PkgConfig::MOSQUITTO)
target_compile_options(orientation_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_library(mini_svs_message mini_svs_message.cc)
target_link_libraries(mini_svs_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(mini_svs_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(mini_svs_bridge mini_svs_bridge.cc)
target_link_libraries(mini_svs_bridge PRIVATE mini_svs_message firmware_clock PkgConfig::MOSQUITTO)
target_compile_options(mini_svs_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_library(dvl_message dvl_message.cc)
target_link_libraries(dvl_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(dvl_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(dvl_bridge dvl_bridge.cc)
target_link_libraries(dvl_bridge PRIVATE dvl_message firmware_clock PkgConfig::MOSQUITTO)
target_compile_options(dvl_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_library(thruster_message thruster_message.cc)
target_link_libraries(thruster_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(thruster_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(thruster_bridge thruster_bridge.cc)
target_link_libraries(thruster_bridge PRIVATE thruster_message PkgConfig::MOSQUITTO)
target_compile_options(thruster_bridge PRIVATE -Wall -Wextra -Wpedantic)

include(CTest)
if(BUILD_TESTING)
  # Unit tests for the pure conversion code, in tests/ (no Gazebo, MQTT or Docker needed).
  foreach(name altimeter_message orientation_message mini_svs_message dvl_message thruster_message firmware_clock)
    add_executable(test_${name} tests/test_${name}.cc)
    target_link_libraries(test_${name} PRIVATE ${name})
    target_include_directories(test_${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_options(test_${name} PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
endif()
