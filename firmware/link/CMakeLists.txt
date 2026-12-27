# PC build of the Dragon Link core and its tests. The firmware itself is built
# separately with ESP-IDF, see esp/ and README.md.
#
#   cmake -S . -B ~/build-link/host && cmake --build ~/build-link/host -j
#   ctest --test-dir ~/build-link/host --output-on-failure
#
# Options
#   -DDL_SANITIZE=address,undefined   find memory errors and undefined behaviour
#   -DDL_SANITIZE=thread              find missing locks
cmake_minimum_required(VERSION 3.16)
project(dragon_link_core C)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()
set(DL_SANITIZE "" CACHE STRING "Value for -fsanitize=, empty for none")

set(DL_CORE_SOURCES
  core/dl_cli.c
  core/dl_config.c
  core/dl_lidar.c
  core/dl_link.c
  core/dl_mavlink.c
  core/dl_msg_table.c
  core/dl_power.c
  core/dl_queue.c
  core/dl_ranging.c
  core/dl_tof.c)

add_library(dl_options INTERFACE)
target_compile_options(dl_options INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Wstrict-prototypes -Werror)
if(DL_SANITIZE)
  target_compile_options(dl_options INTERFACE
    -fsanitize=${DL_SANITIZE} -fno-sanitize-recover=all -fno-omit-frame-pointer)
  target_link_options(dl_options INTERFACE -fsanitize=${DL_SANITIZE})
endif()

function(dl_core name type)
  add_library(${name} ${type} ${DL_CORE_SOURCES})
  target_include_directories(${name} PUBLIC include core)
  set_target_properties(${name} PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
  target_link_libraries(${name} PRIVATE dl_options PUBLIC m)
endfunction()

dl_core(dragon_link STATIC)
dl_core(dragon_link_shared SHARED) # for python/dragon_link.py
set_target_properties(dragon_link_shared PROPERTIES OUTPUT_NAME dragon_link)

enable_testing()
find_package(Threads REQUIRED)
foreach(test protocol mavlink queue ranging lidar power tof config link airframes latency cli
             threads)
  add_executable(test_${test} tests/test_${test}.c)
  target_compile_options(test_${test} PRIVATE -Wall -Wextra)
  target_compile_definitions(test_${test} PRIVATE
    DL_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
  target_link_libraries(test_${test} PRIVATE dragon_link Threads::Threads)
  if(DL_SANITIZE)
    target_compile_options(test_${test} PRIVATE -fsanitize=${DL_SANITIZE} -fno-sanitize-recover=all)
    target_link_options(test_${test} PRIVATE -fsanitize=${DL_SANITIZE})
  endif()
  add_test(NAME ${test} COMMAND test_${test})
  set_tests_properties(${test} PROPERTIES TIMEOUT 300)
endforeach()

# ST's sensor driver with our platform layer, against a simulated sensor. ST's own
# file is compiled without our warnings; it reads numbers at odd addresses, which
# the processors in question allow.
set(DL_SENSOR esp/components/vl53l7cx)
add_executable(test_sensor tests/test_sensor.c ${DL_SENSOR}/dl_sensor.c ${DL_SENSOR}/platform.c
  ${DL_SENSOR}/st/vl53l7cx_api.c)
target_include_directories(test_sensor PRIVATE ${DL_SENSOR})
target_include_directories(test_sensor SYSTEM PRIVATE ${DL_SENSOR}/st)
target_link_libraries(test_sensor PRIVATE dragon_link)
set_source_files_properties(tests/test_sensor.c ${DL_SENSOR}/dl_sensor.c ${DL_SENSOR}/platform.c
  PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wshadow;-Wconversion")
if(DL_SANITIZE)
  target_compile_options(test_sensor PRIVATE -fsanitize=${DL_SANITIZE} -fno-sanitize-recover=all)
  target_link_options(test_sensor PRIVATE -fsanitize=${DL_SANITIZE})
  set_source_files_properties(${DL_SENSOR}/st/vl53l7cx_api.c
    PROPERTIES COMPILE_OPTIONS "-fno-sanitize=alignment")
endif()
add_test(NAME sensor COMMAND test_sensor)
set_tests_properties(sensor PROPERTIES TIMEOUT 300)

# Tests that need Python. They are left out if pymavlink is not installed; the
# firmware and the C tests do not depend on it.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import pymavlink"
    RESULT_VARIABLE no_pymavlink OUTPUT_QUIET ERROR_QUIET)
  if(NOT no_pymavlink)
    add_test(NAME message_table_up_to_date
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_msg_table.py --check)
    if(NOT DL_SANITIZE)
      add_test(NAME python_binding
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/python/dragon_link.py
          --library $<TARGET_FILE:dragon_link_shared>)
    endif()
  else()
    message(STATUS "pymavlink not found: skipping the Python tests")
  endif()
endif()
