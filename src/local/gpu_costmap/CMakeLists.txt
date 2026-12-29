cmake_minimum_required(VERSION 3.24)   # CMAKE_CUDA_ARCHITECTURES=native (Ubuntu 24.04 ships 3.28)
# Locate CUDA before project(), so nvcc is not required on PATH.
if(NOT CMAKE_CUDA_COMPILER AND NOT CUDAToolkit_ROOT)
  foreach(_v CUDAToolkit_ROOT CUDA_HOME CUDA_PATH)
    if(DEFINED ENV{${_v}} AND EXISTS "$ENV{${_v}}/bin/nvcc")
      set(CUDAToolkit_ROOT "$ENV{${_v}}")
      break()
    endif()
  endforeach()
endif()
if(NOT CMAKE_CUDA_COMPILER AND NOT CUDAToolkit_ROOT)
  find_program(_nvcc_on_path nvcc)
  if(_nvcc_on_path AND NOT _nvcc_on_path MATCHES "/hpc_sdk/.*/compilers/bin/")
    get_filename_component(CUDAToolkit_ROOT "${_nvcc_on_path}/../.." ABSOLUTE)
  else()
    # For HPC SDK installs, select the newest real toolkit directory that contains libcudart.
    file(GLOB _cands
      /opt/nvidia/hpc_sdk/Linux_*/*/cuda/*/bin/nvcc
      /usr/local/cuda/bin/nvcc
      /usr/local/cuda-*/bin/nvcc)
    set(_roots "")
    foreach(_c IN LISTS _cands)
      file(REAL_PATH "${_c}/../.." _r)
      if(_r MATCHES "/hpc_sdk/" AND NOT _r MATCHES "/cuda/[0-9]+\\.[0-9]+$")
        continue()
      endif()
      file(GLOB _rt "${_r}/lib64/libcudart.so*" "${_r}/targets/*/lib/libcudart.so*")
      if(_rt)
        list(APPEND _roots "${_r}")
      endif()
    endforeach()
    list(REMOVE_DUPLICATES _roots)
    if(_roots)
      list(SORT _roots COMPARE NATURAL ORDER DESCENDING)
      list(GET _roots 0 CUDAToolkit_ROOT)
    endif()
  endif()
endif()
if(CUDAToolkit_ROOT AND NOT CMAKE_CUDA_COMPILER)
  set(CMAKE_CUDA_COMPILER "${CUDAToolkit_ROOT}/bin/nvcc")
endif()
if(CUDAToolkit_ROOT)
  set(CUDAToolkit_ROOT "${CUDAToolkit_ROOT}" CACHE PATH "CUDA toolkit root" FORCE)
  message(STATUS "Using CUDA toolkit: ${CUDAToolkit_ROOT}")
endif()
project(gpu_costmap LANGUAGES CXX CUDA)

if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  set(CMAKE_CUDA_ARCHITECTURES native)  # override: --cmake-args -DCMAKE_CUDA_ARCHITECTURES=86
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CUDA_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(CUDAToolkit REQUIRED)
# Embed the CUDA runtime path (RPATH) so plugins load without LD_LIBRARY_PATH.
message(STATUS "CUDA runtime dir (baked in as RPATH): ${CUDAToolkit_LIBRARY_DIR}")
set(CMAKE_INSTALL_RPATH "${CUDAToolkit_LIBRARY_DIR}")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Core library: CUDA builder and process-wide registry (no ROS).
add_library(gpu_costmap_core SHARED
  src/gpu_costmap.cu
  src/registry.cpp)
target_include_directories(gpu_costmap_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(gpu_costmap_core PUBLIC CUDA::cudart)
set_target_properties(gpu_costmap_core PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  CUDA_SEPARABLE_COMPILATION OFF)

# Costmap layer plugin.
add_library(gpu_costmap_layer SHARED src/gpu_costmap_layer.cpp)
target_link_libraries(gpu_costmap_layer gpu_costmap_core)
ament_target_dependencies(gpu_costmap_layer
  rclcpp nav2_costmap_2d pluginlib sensor_msgs tf2 tf2_ros tf2_geometry_msgs)

pluginlib_export_plugin_description_file(nav2_costmap_2d gpu_costmap_layer.xml)

install(TARGETS gpu_costmap_core EXPORT export_gpu_costmap
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS gpu_costmap_layer
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_targets(export_gpu_costmap HAS_LIBRARY_TARGET)
ament_export_dependencies(CUDAToolkit)
ament_package()
