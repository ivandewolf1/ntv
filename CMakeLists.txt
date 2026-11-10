cmake_minimum_required(VERSION 3.6)
project(ntv)

add_executable(testApp
  test/main.C
  test/test_nvec2.C
  test/test_nvec3.C
  test/test_nmat3.C
  test/test_nmat4.C
  test/test_nquat.C
)
target_include_directories(testApp PRIVATE src test)
