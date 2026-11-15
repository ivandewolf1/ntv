cmake_minimum_required(VERSION 3.6)
project(RTIOW)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(rtiow src/main.cc)
target_include_directories(rtiow PRIVATE
  src
  ${CMAKE_CURRENT_SOURCE_DIR}/../../src
)
