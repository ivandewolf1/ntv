cmake_minimum_required(VERSION 3.18)

# Set before project() so CUDA enable picks it up.
# Override with e.g. cmake -DCMAKE_CUDA_ARCHITECTURES=86 ..
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES OR CMAKE_CUDA_ARCHITECTURES STREQUAL "")
  if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.24")
    set(CMAKE_CUDA_ARCHITECTURES native)
  else()
    set(CMAKE_CUDA_ARCHITECTURES 75)
  endif()
endif()

project(rtiow_cuda LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

find_package(CUDAToolkit REQUIRED)

add_executable(rtiow_cuda src/main.cu)

set_target_properties(rtiow_cuda PROPERTIES
  CUDA_SEPARABLE_COMPILATION ON
  CUDA_RESOLVE_DEVICE_SYMBOLS ON
)

target_include_directories(rtiow_cuda PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/../../src
)

# ntv device methods: #define NTL_HD __host__ __device__ before including nvec3.h
target_compile_options(rtiow_cuda PRIVATE
  $<$<COMPILE_LANGUAGE:CUDA>:-DNTL_HD=__host__\ __device__>
  $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr>
)

target_link_libraries(rtiow_cuda PRIVATE CUDA::cudart)

message(STATUS "CUDA architectures: ${CMAKE_CUDA_ARCHITECTURES}")
