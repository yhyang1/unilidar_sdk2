cmake_minimum_required(VERSION 3.10)
project(unilidar_time_probe LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(unilidar_time_protocol
  src/protocol.cpp
)
target_include_directories(unilidar_time_protocol PUBLIC include)
target_compile_options(unilidar_time_protocol PRIVATE -Wall -Wextra -Wpedantic)

add_executable(unilidar_time_probe
  src/main.cpp
)
target_include_directories(unilidar_time_probe PRIVATE
  include
  ../../include
)
target_link_libraries(unilidar_time_probe PRIVATE
  unilidar_time_protocol
  ${CMAKE_CURRENT_SOURCE_DIR}/../../lib/${CMAKE_SYSTEM_PROCESSOR}/libunilidar_sdk2.a
  pthread
)
target_compile_options(unilidar_time_probe PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(test_protocol tests/test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE unilidar_time_protocol)
add_test(NAME protocol COMMAND test_protocol)

find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  add_test(NAME analyzer
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_analyze.py
  )
endif()
