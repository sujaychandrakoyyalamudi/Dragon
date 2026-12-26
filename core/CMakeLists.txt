cmake_minimum_required(VERSION 3.16)
project(dragon_core CXX C)

option(DRAGON_SANITIZE "Build with address and undefined-behaviour sanitizers" OFF)
option(DRAGON_TESTS "Build the tests" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# No fused multiply-add, so x86 and ARM builds round the same way.
add_compile_options(-Wall -Wextra -Wpedantic -Werror -ffp-contract=off)
if(DRAGON_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -g)
  add_link_options(-fsanitize=address,undefined)
endif()

add_library(core_objects OBJECT src/dragon_core.cpp src/tracker.cpp src/planner.cpp src/obstacles.cpp src/mission.cpp)
target_include_directories(core_objects PUBLIC include)
target_compile_options(core_objects PRIVATE -fno-exceptions -fno-rtti)
set_target_properties(core_objects PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(dragon_core STATIC $<TARGET_OBJECTS:core_objects>)
add_library(dragon_core_shared SHARED $<TARGET_OBJECTS:core_objects>)
set_target_properties(dragon_core_shared PROPERTIES OUTPUT_NAME dragon_core)
target_include_directories(dragon_core PUBLIC include)
target_include_directories(dragon_core_shared PUBLIC include)

if(DRAGON_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
