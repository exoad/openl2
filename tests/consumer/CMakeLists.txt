cmake_minimum_required(VERSION 3.16)
project(openl2_consumer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CONSUMER_MODE STREQUAL "subdir")
  add_subdirectory(${OPENL2_SOURCE_DIR} openl2)
else()
  find_package(openl2 0.1 REQUIRED)
endif()

add_executable(consumer main.cxx)
target_link_libraries(consumer PRIVATE openl2::openl2)
