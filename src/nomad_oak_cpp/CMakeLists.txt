cmake_minimum_required(VERSION 3.16)
project(nomad_oak_cpp VERSION 0.1.0 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(depthai CONFIG REQUIRED)
find_package(Threads REQUIRED)

# The current OAK pipeline uses the DepthAI 2.x API. Do not silently select 3.x.
if(DEFINED depthai_VERSION AND NOT depthai_VERSION VERSION_LESS "3.0.0")
  message(FATAL_ERROR "nomad_oak_cpp requires DepthAI 2.x; found ${depthai_VERSION}")
endif()

add_executable(oak_publisher src/oak_publisher.cpp)
target_compile_features(oak_publisher PRIVATE cxx_std_17)
set_target_properties(oak_publisher PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(oak_publisher PRIVATE -Wall -Wextra -Wpedantic)

# Some native ROS exports aggregate every message generator, including the
# Python extension, into C++ dependency interfaces. Filter only those entries
# in this configure's imported-target graph; installed ROS files stay untouched.
function(nomad_cpp_only_interface target)
  if(NOT TARGET "${target}")
    return()
  endif()
  get_property(visited_targets GLOBAL PROPERTY NOMAD_CPP_ONLY_VISITED_TARGETS)
  if("${target}" IN_LIST visited_targets)
    return()
  endif()
  set_property(GLOBAL APPEND PROPERTY NOMAD_CPP_ONLY_VISITED_TARGETS "${target}")
  get_target_property(dependencies "${target}" INTERFACE_LINK_LIBRARIES)
  if(NOT dependencies)
    return()
  endif()
  set(cpp_dependencies "")
  foreach(dependency IN LISTS dependencies)
    if(dependency MATCHES "__rosidl_generator_py")
      continue()
    endif()
    list(APPEND cpp_dependencies "${dependency}")
    if(TARGET "${dependency}")
      nomad_cpp_only_interface("${dependency}")
    endif()
  endforeach()
  set_property(TARGET "${target}" PROPERTY INTERFACE_LINK_LIBRARIES "${cpp_dependencies}")
endfunction()

set(nomad_cpp_dependencies
  rclcpp::rclcpp
  rcl_interfaces::rcl_interfaces__rosidl_typesupport_cpp
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  std_msgs::std_msgs__rosidl_typesupport_cpp
  builtin_interfaces::builtin_interfaces__rosidl_typesupport_cpp)
foreach(dependency IN LISTS nomad_cpp_dependencies)
  nomad_cpp_only_interface("${dependency}")
endforeach()
target_link_libraries(oak_publisher PRIVATE ${nomad_cpp_dependencies} depthai::core Threads::Threads)

enable_testing()
add_executable(imu_sync_test test/imu_sync_test.cpp)
target_compile_features(imu_sync_test PRIVATE cxx_std_17)
target_compile_options(imu_sync_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME oak_imu_sync COMMAND imu_sync_test)
install(TARGETS oak_publisher DESTINATION lib/${PROJECT_NAME})
ament_package()

