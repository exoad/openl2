# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 Jiaming Meng (exoad)

cmake_minimum_required(VERSION 3.21)
project(openl2 VERSION 0.4.2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(OPENL2_BUILD_TESTS "Build the tests and the example" ${PROJECT_IS_TOP_LEVEL})
option(OPENL2_WERROR "Treat warnings in the tests and examples as errors" OFF)
option(OPENL2_INSTALL "Install the headers and the CMake package" ${PROJECT_IS_TOP_LEVEL})

add_library(openl2 INTERFACE)
add_library(openl2::openl2 ALIAS openl2)
target_compile_features(openl2 INTERFACE cxx_std_20)
# SYSTEM keeps warnings inside the header out of a consumer's build; this tree's own
if(PROJECT_IS_TOP_LEVEL)
  target_include_directories(openl2 INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
else()
  target_include_directories(openl2 SYSTEM INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
endif()
target_include_directories(openl2 SYSTEM INTERFACE $<INSTALL_INTERFACE:include>)

if(OPENL2_BUILD_TESTS)
  enable_testing()
  if(MSVC)
    set(OPENL2_WARN /W4)
  else()
    set(OPENL2_WARN -Wall -Wextra -Wpedantic)
    if(OPENL2_WERROR)
      list(APPEND OPENL2_WARN -Werror)
    endif()
    # The SIMD plane count is held to the scalar one exactly, which a fused multiply-add in the scalar alone breaks.
    list(APPEND OPENL2_WARN -ffp-contract=off)
  endif()

  add_executable(test_openl2 tests/test_openl2.cxx)
  target_link_libraries(test_openl2 PRIVATE openl2)
  target_compile_options(test_openl2 PRIVATE ${OPENL2_WARN})
  add_test(NAME openl2 COMMAND test_openl2)

  foreach(t health host floor turn capture)
    add_executable(test_${t} tests/test_${t}.cxx)
    target_link_libraries(test_${t} PRIVATE openl2)
    target_compile_options(test_${t} PRIVATE ${OPENL2_WARN})
    add_test(NAME ${t} COMMAND test_${t})
  endforeach()

  add_executable(test_no_global_names tests/test_no_global_names.cxx)
  target_link_libraries(test_no_global_names PRIVATE openl2)
  target_compile_options(test_no_global_names PRIVATE ${OPENL2_WARN})
  add_test(NAME no_global_names COMMAND test_no_global_names)

  add_executable(openl2_replay examples/replay.cxx)
  target_link_libraries(openl2_replay PRIVATE openl2)
  target_compile_options(openl2_replay PRIVATE ${OPENL2_WARN})
  add_test(NAME replay COMMAND openl2_replay ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap)
  set_tests_properties(replay PROPERTIES PASS_REGULAR_EXPRESSION "turn 1")
  add_test(NAME replay_options COMMAND openl2_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap --step 0.0001 --real-time)
  set_tests_properties(replay_options PROPERTIES PASS_REGULAR_EXPRESSION "turn 1")
  add_test(NAME replay_turns COMMAND openl2_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap --turns 2)
  set_tests_properties(replay_turns PROPERTIES
    PASS_REGULAR_EXPRESSION "turn 2:"
    FAIL_REGULAR_EXPRESSION "turn 3:")
  add_test(NAME replay_wait_warm COMMAND openl2_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap --wait-warm)
  set_tests_properties(replay_wait_warm PROPERTIES
    PASS_REGULAR_EXPRESSION "holding turns until apd 45.0 C"
    FAIL_REGULAR_EXPRESSION "turn [0-9]+:")
  add_test(NAME replay_warm_target COMMAND openl2_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap --wait-warm --warm-target 37)
  set_tests_properties(replay_warm_target PROPERTIES
    PASS_REGULAR_EXPRESSION "turn [0-9]+:"
    FAIL_REGULAR_EXPRESSION "wait-warm: warming")
  add_test(NAME replay_json COMMAND openl2_replay
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap --json)
  set_tests_properties(replay_json PROPERTIES
    PASS_REGULAR_EXPRESSION "\"turns\":4,\"turnPoints\":26059")

  add_executable(openl2_capture_info examples/capture_info.cxx)
  target_link_libraries(openl2_capture_info PRIVATE openl2)
  target_compile_options(openl2_capture_info PRIVATE ${OPENL2_WARN})
  add_test(NAME capture_info COMMAND openl2_capture_info
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap)
  set_tests_properties(capture_info PROPERTIES PASS_REGULAR_EXPRESSION "230 datagrams, 235 packets")
  add_test(NAME capture_info_json COMMAND openl2_capture_info
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap --json)
  set_tests_properties(capture_info_json PROPERTIES
    PASS_REGULAR_EXPRESSION "\"datagrams\":230,\"packets\":235")

  add_test(NAME json_fields COMMAND ${CMAKE_COMMAND}
    -DCAPTURE_INFO=$<TARGET_FILE:openl2_capture_info>
    -DREPLAY=$<TARGET_FILE:openl2_replay>
    -DCAPTURE=${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap
    -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/check_json.cmake)

  if(UNIX)
    add_library(openl2_snippet OBJECT examples/snippet.cxx)
    target_link_libraries(openl2_snippet PRIVATE openl2)
    target_compile_options(openl2_snippet PRIVATE ${OPENL2_WARN})
    target_compile_definitions(openl2_snippet PRIVATE main=snippet_main recv=snippet_recv
      sendto=snippet_sendto)
    # glibc's fortified recv binds to the real symbol under any -O, past the rename above.
    target_compile_options(openl2_snippet PRIVATE -U_FORTIFY_SOURCE)
    add_executable(test_readme_snippet tests/test_readme_snippet.cxx $<TARGET_OBJECTS:openl2_snippet>)
    target_link_libraries(test_readme_snippet PRIVATE openl2)
    target_compile_options(test_readme_snippet PRIVATE ${OPENL2_WARN})
    add_test(NAME readme_snippet_decodes COMMAND test_readme_snippet
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/l2_turns.l2cap)
  endif()
  add_test(NAME readme_snippet COMMAND ${CMAKE_COMMAND}
    -DREADME=${CMAKE_CURRENT_SOURCE_DIR}/README.md
    -DSNIPPET=${CMAKE_CURRENT_SOURCE_DIR}/examples/snippet.cxx
    -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/check_readme.cmake)

  add_test(NAME license_lines COMMAND ${CMAKE_COMMAND}
    -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/check_license.cmake)

  add_test(NAME consumer COMMAND ${CMAKE_COMMAND}
    -DBUILD_DIR=${CMAKE_BINARY_DIR}
    -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/check_consumer.cmake)

  if(UNIX)
    add_executable(openl2_read examples/read.cxx)
    target_link_libraries(openl2_read PRIVATE openl2)
    target_compile_options(openl2_read PRIVATE ${OPENL2_WARN})
  endif()
endif()

if(OPENL2_INSTALL)
  include(GNUInstallDirs)
  include(CMakePackageConfigHelpers)

  install(TARGETS openl2 EXPORT openl2Targets)
  install(FILES include/openl2.hxx include/openl2_types.hxx include/openl2_health.hxx
    include/openl2_host.hxx include/openl2_floor.hxx include/openl2_turn.hxx
    include/openl2_capture.hxx
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  install(EXPORT openl2Targets NAMESPACE openl2:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/openl2)

  configure_package_config_file(cmake/openl2Config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/openl2Config.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/openl2)
  write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/openl2ConfigVersion.cmake
    COMPATIBILITY SameMajorVersion ARCH_INDEPENDENT)
  install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/openl2Config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/openl2ConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/openl2)
endif()
