cmake_minimum_required(VERSION 3.16)
project(blucy_altimeter_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ignition-transport11 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(MOSQUITTO REQUIRED IMPORTED_TARGET libmosquitto)

add_library(altimeter_message altimeter_message.cc)
target_link_libraries(altimeter_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(altimeter_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(altimeter_bridge altimeter_bridge.cc)
target_link_libraries(altimeter_bridge PRIVATE altimeter_message PkgConfig::MOSQUITTO)
target_compile_options(altimeter_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_library(orientation_message orientation_message.cc)
target_link_libraries(orientation_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(orientation_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(orientation_bridge orientation_bridge.cc)
target_link_libraries(orientation_bridge PRIVATE orientation_message PkgConfig::MOSQUITTO)
target_compile_options(orientation_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_executable(clock_orientation_probe clock_orientation_probe.cc)
target_link_libraries(clock_orientation_probe PRIVATE orientation_message PkgConfig::MOSQUITTO)
target_compile_options(clock_orientation_probe PRIVATE -Wall -Wextra -Wpedantic)

add_library(mini_svs_message mini_svs_message.cc)
target_link_libraries(mini_svs_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(mini_svs_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(mini_svs_bridge mini_svs_bridge.cc)
target_link_libraries(mini_svs_bridge PRIVATE mini_svs_message PkgConfig::MOSQUITTO)
target_compile_options(mini_svs_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_library(dvl_message dvl_message.cc)
target_link_libraries(dvl_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(dvl_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(dvl_bridge dvl_bridge.cc)
target_link_libraries(dvl_bridge PRIVATE dvl_message PkgConfig::MOSQUITTO)
target_compile_options(dvl_bridge PRIVATE -Wall -Wextra -Wpedantic)

add_library(thruster_message thruster_message.cc)
target_link_libraries(thruster_message PUBLIC ignition-transport11::ignition-transport11)
target_compile_options(thruster_message PRIVATE -Wall -Wextra -Wpedantic)

add_executable(thruster_bridge thruster_bridge.cc)
target_link_libraries(thruster_bridge PRIVATE thruster_message PkgConfig::MOSQUITTO)
target_compile_options(thruster_bridge PRIVATE -Wall -Wextra -Wpedantic)

include(CTest)
if(BUILD_TESTING)
  add_executable(test_altimeter_message test_altimeter_message.cc)
  target_link_libraries(test_altimeter_message PRIVATE altimeter_message)
  target_compile_options(test_altimeter_message PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME altimeter_message COMMAND test_altimeter_message)
  add_executable(test_orientation_message test_orientation_message.cc)
  target_link_libraries(test_orientation_message PRIVATE orientation_message dvl_message)
  target_compile_options(test_orientation_message PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME orientation_message COMMAND test_orientation_message)
  add_executable(test_mini_svs_message test_mini_svs_message.cc)
  target_link_libraries(test_mini_svs_message PRIVATE mini_svs_message)
  target_compile_options(test_mini_svs_message PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME mini_svs_message COMMAND test_mini_svs_message)
  add_executable(test_thruster_message test_thruster_message.cc)
  target_link_libraries(test_thruster_message PRIVATE thruster_message)
  target_compile_options(test_thruster_message PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME thruster_message COMMAND test_thruster_message)
endif()
