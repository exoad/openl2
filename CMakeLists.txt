cmake_minimum_required(VERSION 3.16)
project(openl2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(openl2 INTERFACE)
target_include_directories(openl2 INTERFACE include)

enable_testing()
add_executable(test_openl2 tests/test_openl2.cxx)
target_link_libraries(test_openl2 PRIVATE openl2)
target_compile_options(test_openl2 PRIVATE -Wall -Wextra)
add_test(NAME openl2 COMMAND test_openl2)

if(UNIX)
  add_executable(openl2_read examples/read.cxx)
  target_link_libraries(openl2_read PRIVATE openl2)
  target_compile_options(openl2_read PRIVATE -Wall -Wextra)
endif()
