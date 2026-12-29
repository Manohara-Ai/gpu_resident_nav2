cmake_minimum_required(VERSION 3.24)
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
project(gpu_mppi_controller LANGUAGES CXX CUDA)

if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  set(CMAKE_CUDA_ARCHITECTURES native)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CUDA_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(CUDAToolkit REQUIRED)
# Embed the CUDA runtime path (RPATH) so plugins load without LD_LIBRARY_PATH.
message(STATUS "CUDA runtime dir (baked in as RPATH): ${CUDAToolkit_LIBRARY_DIR}")
set(CMAKE_INSTALL_RPATH "${CUDAToolkit_LIBRARY_DIR}")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
find_package(gpu_costmap REQUIRED)      # registry + CostmapView (libgpu_costmap_core.so)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(angles REQUIRED)

# CUDA MPPI core (no ROS).
add_library(gpu_mppi_core SHARED src/gpu_mppi.cu)
target_include_directories(gpu_mppi_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(gpu_mppi_core PUBLIC CUDA::cudart)
set_target_properties(gpu_mppi_core PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  CUDA_SEPARABLE_COMPILATION OFF)

# Controller plugin.
add_library(gpu_mppi_controller SHARED src/gpu_mppi_controller.cpp)
target_link_libraries(gpu_mppi_controller gpu_mppi_core gpu_costmap::gpu_costmap_core)
ament_target_dependencies(gpu_mppi_controller
  rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util nav_msgs geometry_msgs visualization_msgs
  pluginlib tf2 tf2_ros tf2_geometry_msgs angles)

pluginlib_export_plugin_description_file(nav2_core gpu_mppi_controller.xml)

install(TARGETS gpu_mppi_core gpu_mppi_controller
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_package()
