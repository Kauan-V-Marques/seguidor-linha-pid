# Host build of the unit tests, independent of PlatformIO.
# Used by CI to run every suite with -Werror and AddressSanitizer/UBSan:
#   cmake -S . -B build -DSANITIZE=ON && cmake --build build && ctest --test-dir build
cmake_minimum_required(VERSION 3.16)
project(seguidor_linha_pid_tests LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(SANITIZE "Build tests with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

if(SANITIZE)
  set(SAN_FLAGS -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_compile_options(${SAN_FLAGS})
  add_link_options(${SAN_FLAGS})
endif()

include(FetchContent)
FetchContent_Declare(
  unity
  GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
  GIT_TAG v2.6.0
  GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(unity)

# Hardware-independent logic (everything under lib/)
add_library(robot_logic STATIC
  lib/Pid/src/Pid.cpp
  lib/LineSensor/src/LineSensor.cpp
  lib/Robot/src/RobotStateMachine.cpp
)
target_include_directories(robot_logic PUBLIC
  include
  lib/Pid/src
  lib/LineSensor/src
  lib/Robot/src
)

set(WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Werror)
target_compile_options(robot_logic PRIVATE ${WARNINGS})

enable_testing()
file(GLOB TEST_DIRS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/test ${CMAKE_CURRENT_SOURCE_DIR}/test/test_*)
foreach(suite IN LISTS TEST_DIRS)
  file(GLOB suite_sources ${CMAKE_CURRENT_SOURCE_DIR}/test/${suite}/*.cpp)
  add_executable(${suite} ${suite_sources})
  target_link_libraries(${suite} PRIVATE robot_logic unity m)
  target_compile_options(${suite} PRIVATE ${WARNINGS})
  add_test(NAME ${suite} COMMAND ${suite})
endforeach()
