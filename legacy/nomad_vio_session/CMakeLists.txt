cmake_minimum_required(VERSION 3.16)
project(nomad_vio_session)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(vio_session src/vio_session.cpp)
target_compile_features(vio_session PRIVATE cxx_std_17)
target_compile_options(vio_session PRIVATE -Wall -Wextra -Wpedantic)

# Some native ROS exports aggregate every message generator, including the
# Python extension, into C++ dependency interfaces. That extension is not a
# dependency of this application or of librclcpp.so. Filter only those entries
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
  nav_msgs::nav_msgs__rosidl_typesupport_cpp
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  std_msgs::std_msgs__rosidl_typesupport_cpp)
foreach(dependency IN LISTS nomad_cpp_dependencies)
  nomad_cpp_only_interface("${dependency}")
endforeach()
target_link_libraries(vio_session PRIVATE ${nomad_cpp_dependencies})
install(TARGETS vio_session DESTINATION lib/${PROJECT_NAME})

ament_package()
