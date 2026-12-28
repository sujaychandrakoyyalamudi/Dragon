add_executable(core_tests main.cpp test_geometry.cpp test_tracker.cpp test_planner.cpp test_obstacles.cpp test_mission.cpp test_wrong_inputs.cpp test_bystanders.cpp test_abi.cpp header_in_c.c)
target_include_directories(core_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(core_tests dragon_core)
set_source_files_properties(main.cpp PROPERTIES COMPILE_OPTIONS -Wno-mismatched-new-delete)  # g++ inlines the replaced operators
if(DRAGON_SANITIZE)
  target_compile_definitions(core_tests PRIVATE DRAGON_SLOW_BUILD)
endif()
add_test(NAME core_tests COMMAND core_tests)

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND AND NOT DRAGON_SANITIZE)  # a sanitized library needs a sanitized interpreter
  add_test(NAME python_binding COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_binding.py)
  set_tests_properties(python_binding PROPERTIES ENVIRONMENT "DRAGON_CORE_LIB=$<TARGET_FILE:dragon_core_shared>")
endif()
