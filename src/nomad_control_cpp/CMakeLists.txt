# ROS가 없는 PC에서는 계산·상태 머신만, Humble 환경에서는 실제 ROS 노드도 빌드합니다.
cmake_minimum_required(VERSION 3.16)
project(nomad_control_cpp LANGUAGES C CXX)

# 2026-11-16: warnings on for this package's code (it builds clean with them), so new mistakes show at build time.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall> $<$<COMPILE_LANGUAGE:CXX>:-Wextra>)
endif()

find_package(ament_cmake QUIET)
option(NOMAD_BUILD_ROS2 "Build the ROS 2 VESC trial node" ${ament_cmake_FOUND})

add_library(nomad_mapping src/vesc_mapping.cpp)
target_include_directories(nomad_mapping PUBLIC include)
target_compile_features(nomad_mapping PUBLIC cxx_std_17)
set_target_properties(nomad_mapping PROPERTIES CXX_EXTENSIONS OFF)

add_library(nomad_trial src/trial_controller.cpp)
target_link_libraries(nomad_trial PUBLIC nomad_mapping)

add_library(nomad_raw_trial src/raw_trial.cpp)
target_link_libraries(nomad_raw_trial PUBLIC nomad_trial)

add_executable(nomad_convert src/main.cpp)
target_include_directories(nomad_convert PRIVATE config third_party)
target_link_libraries(nomad_convert PRIVATE nomad_mapping)

find_package(Threads REQUIRED)
add_library(nomad_gui_http INTERFACE)
target_include_directories(nomad_gui_http INTERFACE include third_party)
target_compile_features(nomad_gui_http INTERFACE cxx_std_17)
target_link_libraries(nomad_gui_http INTERFACE Threads::Threads)
if(WIN32)
  target_link_libraries(nomad_gui_http INTERFACE ws2_32 crypt32)
endif()
add_executable(nomad_gui_preview src/gui_preview.cpp)
target_link_libraries(nomad_gui_preview PRIVATE nomad_gui_http)

# 라이브러리 계약 검사와 명령행 입력 검사를 등록합니다.
include(CTest)
if(BUILD_TESTING)
  add_executable(planning_speed_feedback_tests test/test_planning_speed_feedback.cpp)
  target_link_libraries(planning_speed_feedback_tests PRIVATE nomad_mapping)
  add_test(NAME planning_measured_speed_feedback COMMAND planning_speed_feedback_tests)
  add_executable(thermal_guard_tests test/thermal_guard_test.cpp)
  target_include_directories(thermal_guard_tests PRIVATE include)
  target_compile_features(thermal_guard_tests PRIVATE cxx_std_17)
  add_test(NAME esc_thermal_guard COMMAND thermal_guard_tests)
  add_executable(stop_output_tests test/test_stop_output.cpp)
  target_include_directories(stop_output_tests PRIVATE include)
  target_compile_features(stop_output_tests PRIVATE cxx_std_17)
  add_test(NAME stop_output_policy COMMAND stop_output_tests)
  add_executable(stop_load_estimator_tests test/test_stop_load_estimator.cpp)
  target_include_directories(stop_load_estimator_tests PRIVATE include)
  target_compile_features(stop_load_estimator_tests PRIVATE cxx_std_17)
  add_test(NAME stop_load_estimator COMMAND stop_load_estimator_tests)
  # 2026-11-20 (refactor 5b): the motor output stage (motor_output.hpp), what each output call sends.
  add_executable(motor_output_tests test/test_motor_output.cpp)
  target_include_directories(motor_output_tests PRIVATE include)
  target_compile_features(motor_output_tests PRIVATE cxx_std_17)
  add_test(NAME motor_output_stage COMMAND motor_output_tests)
  add_executable(vesc_telemetry_tests test/test_vesc_telemetry.cpp)
  target_include_directories(vesc_telemetry_tests PRIVATE include)
  target_compile_features(vesc_telemetry_tests PRIVATE cxx_std_17)
  add_test(NAME vesc_telemetry_display COMMAND vesc_telemetry_tests)
  add_executable(field_diagnostics_tests test/test_field_diagnostics.cpp)
  target_include_directories(field_diagnostics_tests PRIVATE include)
  target_compile_features(field_diagnostics_tests PRIVATE cxx_std_17)
  add_test(NAME field_diagnostics COMMAND field_diagnostics_tests)
  add_executable(slip_monitor_tests test/test_slip_monitor.cpp)
  target_include_directories(slip_monitor_tests PRIVATE include)
  target_compile_features(slip_monitor_tests PRIVATE cxx_std_17)
  add_test(NAME slip_monitor COMMAND slip_monitor_tests)
  add_executable(planning_start_gate_tests test/test_planning_start_gate.cpp)
  target_link_libraries(planning_start_gate_tests PRIVATE nomad_mapping)
  add_test(NAME planning_start_stability COMMAND planning_start_gate_tests)
  add_executable(planning_supervisor_tests test/test_planning_supervisor.cpp)
  target_link_libraries(planning_supervisor_tests PRIVATE nomad_mapping)
  add_test(NAME planning_supervisor_states COMMAND planning_supervisor_tests)
  add_executable(planning_tests test/test_planning.cpp)
  target_link_libraries(planning_tests PRIVATE nomad_mapping)
  add_test(NAME planning_command_contract COMMAND planning_tests)
  add_executable(steering_record_tests test/test_steering_records.cpp)
  target_link_libraries(steering_record_tests PRIVATE nomad_gui_http)
  add_test(NAME steering_record_storage COMMAND steering_record_tests)
  add_executable(stability_tests test/test_stability.cpp)
  target_link_libraries(stability_tests PRIVATE nomad_trial)
  add_test(NAME stability_envelope COMMAND stability_tests)
  # 브라우저 세션·중단 경쟁 조건은 장치 없는 Node 실행 환경에서 검사합니다.
  find_program(NOMAD_NODE_EXECUTABLE NAMES node nodejs)
  if(NOMAD_NODE_EXECUTABLE)
    add_test(NAME gui_manual_browser_contract
      COMMAND "${NOMAD_NODE_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/gui_manual_browser_test.js")
    set_tests_properties(gui_manual_browser_contract PROPERTIES TIMEOUT 20 LABELS script)
  endif()
  add_executable(gui_http_tests test/test_gui_http.cpp)
  target_link_libraries(gui_http_tests PRIVATE nomad_gui_http)
  target_compile_definitions(gui_http_tests PRIVATE NOMAD_TEST_WEB="${CMAKE_CURRENT_SOURCE_DIR}/web/index.html")
  add_test(NAME gui_http_contract COMMAND gui_http_tests)
  set_tests_properties(gui_http_contract PROPERTIES TIMEOUT 20)
  add_executable(mapping_tests test/test_mapping.cpp)
  target_link_libraries(mapping_tests PRIVATE nomad_mapping)
  add_test(NAME mapping_contract COMMAND mapping_tests)
  add_executable(raw_trial_tests test/test_raw_trial.cpp)
  target_link_libraries(raw_trial_tests PRIVATE nomad_raw_trial)
  add_test(NAME raw_commissioning_contract COMMAND raw_trial_tests)
  add_executable(manual_reverse_tests test/test_manual_reverse.cpp)
  target_link_libraries(manual_reverse_tests PRIVATE nomad_raw_trial)
  add_test(NAME manual_reverse_contract COMMAND manual_reverse_tests)
  add_executable(trial_tests test/test_trial.cpp)
  target_link_libraries(trial_tests PRIVATE nomad_trial)
  add_test(NAME trial_state_machine COMMAND trial_tests)
  # 2026-12-04: 팀 GUI가 읽는 로그 줄(control_trace, vesc_trace, [STOP_RAMP] begin/end)의 문구를 ROS 없이 고정합니다.
  add_executable(log_line_tests test/test_log_lines.cpp)
  target_include_directories(log_line_tests PRIVATE include)
  target_compile_features(log_line_tests PRIVATE cxx_std_17)
  add_test(NAME log_line_text COMMAND log_line_tests)
  # 2026-12-04: GUI 수동 세션 방어(세션 ID·순번·명령 신선도·heartbeat)와 VESC 드라이버 graph 검사(0.1 s 재사용)를 ROS 없이 확인합니다.
  add_executable(manual_session_guard_tests test/test_manual_session_guard.cpp)
  target_include_directories(manual_session_guard_tests PRIVATE include)
  target_compile_features(manual_session_guard_tests PRIVATE cxx_std_17)
  add_test(NAME manual_session_guard COMMAND manual_session_guard_tests)
  add_executable(driver_graph_tests test/test_driver_graph.cpp)
  target_include_directories(driver_graph_tests PRIVATE include)
  target_compile_features(driver_graph_tests PRIVATE cxx_std_17)
  add_test(NAME driver_graph_check COMMAND driver_graph_tests)
  # 2026-12-04: LPP 계획 설정(planning.*)의 읽는 순서·기본값·배포값·거부 문구를 ROS 없이 확인합니다.
  add_executable(planning_config_tests test/test_planning_config.cpp)
  target_include_directories(planning_config_tests PRIVATE include)
  target_compile_features(planning_config_tests PRIVATE cxx_std_17)
  add_test(NAME planning_config_check COMMAND planning_config_tests)
  add_test(NAME cli_zero COMMAND nomad_convert 0 0 0)
  set_tests_properties(cli_zero PROPERTIES PASS_REGULAR_EXPRESSION "motor_erpm=-?0.000000 servo_position=")
  add_test(NAME cli_reject_nonfinite COMMAND nomad_convert nan 0)
  add_test(NAME cli_reject_text COMMAND nomad_convert 0.3oops 0.15)
  # 잘못된 입력은 그 입력의 오류 문구로 끝나야 시험에 통과합니다(2026-12-03: WILL_FAIL은 사용법 오류·충돌로 끝나도
  # 통과했습니다). 두 문구는 main.cpp에서 return 1 바로 앞에만 나옵니다.
  set_tests_properties(cli_reject_nonfinite PROPERTIES PASS_REGULAR_EXPRESSION "Target error: Input is NaN or infinity")
  set_tests_properties(cli_reject_text PROPERTIES PASS_REGULAR_EXPRESSION "Input error: Trailing characters in number")
  # 2026-12-04: PASS_REGULAR_EXPRESSION은 종료 코드를 보지 않으므로, 실패 종료는 같은 명령의 *_exit 시험이 따로 확인합니다.
  add_test(NAME cli_reject_nonfinite_exit COMMAND nomad_convert nan 0)
  add_test(NAME cli_reject_text_exit COMMAND nomad_convert 0.3oops 0.15)
  set_tests_properties(cli_reject_nonfinite_exit cli_reject_text_exit PROPERTIES WILL_FAIL TRUE)
  # 2026-11-19: labels. unit = device-free C++ checks without ROS (the Pi4 quick set: ctest -L unit);
  # ros = node-level ROS tests (PC, about 3 min); script = Python/JS checks of the repo's launch scripts and tools.
  # The Pi4 keeps its own scripts/ (deploys exclude it), so the script tests run on the PC only.
  set_tests_properties(planning_measured_speed_feedback esc_thermal_guard stop_output_policy stop_load_estimator motor_output_stage vesc_telemetry_display
                       field_diagnostics slip_monitor planning_start_stability planning_supervisor_states
                       planning_command_contract steering_record_storage stability_envelope gui_http_contract
                       mapping_contract raw_commissioning_contract manual_reverse_contract trial_state_machine log_line_text
                       manual_session_guard driver_graph_check planning_config_check
                       cli_zero cli_reject_nonfinite cli_reject_text cli_reject_nonfinite_exit cli_reject_text_exit
                       PROPERTIES LABELS unit)
  # 2026-11-19: Python checks that were only run by hand (test/offline_linux.sh, README), now in ctest.
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    set(nomad_script_tests lpp_entry_contract control_trial_recorder)
    # 2026-12-04: Pi용 소스 묶음(Build-Release.ps1)에는 노트북 실행기 linux/가 없으므로 있을 때만 등록합니다.
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/linux")
      add_test(NAME linux_launcher_contract COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_linux_launcher.py")
      list(APPEND nomad_script_tests linux_launcher_contract)
    endif()
    add_test(NAME lpp_entry_contract COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_lpp_entry.py")
    # discover with a path relative to WORKING_DIRECTORY: unittest cannot import an absolute path through a symlink.
    add_test(NAME control_trial_recorder COMMAND "${Python3_EXECUTABLE}" -m unittest discover -q -s scripts
             -p test_record_control_trials.py)
    set_tests_properties(${nomad_script_tests} PROPERTIES
                         TIMEOUT 60 LABELS script WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
  endif()
endif()

if(NOMAD_BUILD_ROS2)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rcl_interfaces REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(vesc_msgs REQUIRED)
  # 계획(LPP) 인터페이스는 항상 빌드합니다. 배포 스크립트와 안내서의 -DNOMAD_ENABLE_PLANNING=ON은 그대로 받습니다.
  option(NOMAD_ENABLE_PLANNING "Planning interface is always built; OFF is refused" ON)
  if(NOT NOMAD_ENABLE_PLANNING)
    message(FATAL_ERROR "NOMAD_ENABLE_PLANNING=OFF 빌드는 더 이상 지원하지 않습니다. -DNOMAD_ENABLE_PLANNING=ON으로 빌드하거나 이 옵션을 빼세요(기존 빌드 폴더는 CMakeCache.txt의 값도 확인).")
  endif()
  find_package(nomad_interfaces REQUIRED)
  find_package(nav_msgs REQUIRED)  # 2026-11-17: fused localization pose for the slip/stuck display
  find_package(builtin_interfaces REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  rosidl_generate_interfaces(${PROJECT_NAME} "srv/ManualControl.srv" "srv/CommissioningControl.srv" "srv/SetSteeringRange.srv" DEPENDENCIES builtin_interfaces)
  rosidl_get_typesupport_target(nomad_typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")
  ament_export_dependencies(rosidl_default_runtime)

  # The node implementation is compiled once and linked by the executable and the ROS tests,
  # so the tests exercise the same optimized code that runs on the Pi.
  add_library(nomad_controller_core STATIC src/controller_node.cpp)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(nomad_controller_core PRIVATE $<$<CONFIG:Release>:-O1>)
  endif()
  target_include_directories(nomad_controller_core PUBLIC include PRIVATE config third_party)
  target_link_libraries(nomad_controller_core nomad_raw_trial "${nomad_typesupport}")
  ament_target_dependencies(nomad_controller_core rclcpp rcl_interfaces std_msgs std_srvs vesc_msgs sensor_msgs)
  ament_target_dependencies(nomad_controller_core nomad_interfaces nav_msgs)

  add_executable(controller_node src/controller_main.cpp)
  target_link_libraries(controller_node nomad_controller_core)
  ament_target_dependencies(controller_node rclcpp)

  add_executable(gui_server src/gui_server.cpp)
  target_link_libraries(gui_server nomad_gui_http "${nomad_typesupport}")
  ament_target_dependencies(gui_server rclcpp std_msgs std_srvs ament_index_cpp)

  if(BUILD_TESTING)
    add_executable(controller_ros_tests test/test_controller_ros.cpp)
    # 실제 노드+HTTP 구현을 포함한 테스트는 Pi에서 과도한 최적화 컴파일 비용을 피합니다.
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(controller_ros_tests PRIVATE -O0)
    endif()
    target_include_directories(controller_ros_tests PRIVATE third_party)
    target_link_libraries(controller_ros_tests nomad_controller_core nomad_gui_http)
    # 2026-11-19: the deployed-config test reads config/*.yaml like --params-file (rcl's own YAML parser).
    find_package(rcl_yaml_param_parser REQUIRED)
    target_compile_definitions(controller_ros_tests PRIVATE NOMAD_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    ament_target_dependencies(controller_ros_tests rclcpp rcl_interfaces std_msgs std_srvs vesc_msgs ament_index_cpp sensor_msgs
                              rcl_yaml_param_parser)
    ament_target_dependencies(controller_ros_tests nomad_interfaces nav_msgs)
    add_test(NAME controller_ros_integration COMMAND controller_ros_tests)
    # The full suite runs about 75-80 s on a desktop PC; leave margin for slower machines.
    # Own DDS domain so a sourced team environment (e.g. domain 42) never sees the test graph.
    set_tests_properties(controller_ros_integration PROPERTIES TIMEOUT 150 LABELS ros
      ENVIRONMENT "ROS_DOMAIN_ID=226;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    # 2026-11-13 stop ramp (LPP STOP / lost input slow down first): its own tests so the full suite keeps its margin.
    # 2026-11-20: two tests, about half the scenarios each (one test took ~65 s of its 90 s); own domains so they
    # can run in parallel (ctest -j).
    add_test(NAME planning_stop_ramp_ros_1 COMMAND controller_ros_tests --stop-ramp-only 1)
    set_tests_properties(planning_stop_ramp_ros_1 PROPERTIES TIMEOUT 90 LABELS ros
      ENVIRONMENT "ROS_DOMAIN_ID=227;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    add_test(NAME planning_stop_ramp_ros_2 COMMAND controller_ros_tests --stop-ramp-only 2)
    set_tests_properties(planning_stop_ramp_ros_2 PROPERTIES TIMEOUT 90 LABELS ros
      ENVIRONMENT "ROS_DOMAIN_ID=228;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    # 2026-11-19: the node as deployed (the four yaml files in the Pi4 order) and what the team GUI reads from it.
    add_test(NAME deployed_config_ros COMMAND controller_ros_tests --deployed-config-only)
    set_tests_properties(deployed_config_ros PROPERTIES TIMEOUT 60 LABELS ros
      ENVIRONMENT "ROS_DOMAIN_ID=230;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    # 2026-12-03: the 1000 ERPM running floor (planning and manual) and the headless resume after a STOP ran only
    # by hand (--running-floor-only, --headless-resume-only); the full run does not include them.
    add_test(NAME running_floor_ros COMMAND controller_ros_tests --running-floor-only)
    set_tests_properties(running_floor_ros PROPERTIES TIMEOUT 90 LABELS ros
      ENVIRONMENT "ROS_DOMAIN_ID=231;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    add_test(NAME headless_resume_ros COMMAND controller_ros_tests --headless-resume-only)
    set_tests_properties(headless_resume_ros PROPERTIES TIMEOUT 90 LABELS ros
      ENVIRONMENT "ROS_DOMAIN_ID=225;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    # Device-free contract: launch the already built production node once.
    add_executable(test_module_pause_contract test/test_module_pause_contract.cpp)
    target_compile_features(test_module_pause_contract PRIVATE cxx_std_17)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(test_module_pause_contract PRIVATE -O0)
    endif()
    ament_target_dependencies(test_module_pause_contract rclcpp std_msgs std_srvs vesc_msgs nomad_interfaces)
    add_dependencies(test_module_pause_contract controller_node)
    add_test(NAME module_pause_auto_resume
      COMMAND test_module_pause_contract $<TARGET_FILE:controller_node>)
    set_tests_properties(module_pause_auto_resume PROPERTIES TIMEOUT 35 LABELS ros
      ENVIRONMENT "ROS_DOMAIN_ID=229;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    add_executable(rpm_floor_ros_tests test/test_rpm_floor_ros.cpp)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(rpm_floor_ros_tests PRIVATE -O0)
    endif()
    target_include_directories(rpm_floor_ros_tests PRIVATE third_party)
    target_link_libraries(rpm_floor_ros_tests nomad_controller_core)
    ament_target_dependencies(rpm_floor_ros_tests rclcpp rcl_interfaces std_msgs std_srvs vesc_msgs sensor_msgs nomad_interfaces)
    add_test(NAME rpm_running_floor_ros COMMAND rpm_floor_ros_tests)
    set_tests_properties(rpm_running_floor_ros PROPERTIES TIMEOUT 30 LABELS ros
      ENVIRONMENT "ROS_DOMAIN_ID=232;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
  endif()
  install(TARGETS controller_node gui_server nomad_convert DESTINATION lib/${PROJECT_NAME})
  install(TARGETS nomad_mapping nomad_trial nomad_raw_trial
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin)
  install(DIRECTORY config web scripts launch DESTINATION share/${PROJECT_NAME})
  install(FILES third_party/httplib.LICENSE third_party/json.LICENSE third_party/SOURCES.txt DESTINATION share/${PROJECT_NAME}/third_party)
  install(FILES GUIDE.ko.txt ROS_TRIAL_GUIDE.ko.txt GUI_GUIDE.ko.txt GUI_START.ko.txt RAW_COMMISSION_GUIDE.ko.txt STABILITY_GUIDE.ko.txt STEERING_CALIBRATION.ko.txt DESTINATION share/${PROJECT_NAME})
  install(FILES AUTONOMY_GUIDE.ko.txt DESTINATION share/${PROJECT_NAME})
endif()

# 2026-12-03: every target of this package (tests added after 11-16 were missing). -Wall -Wextra come from
# add_compile_options at the top; only -Wpedantic is added here.
foreach(target nomad_raw_trial raw_trial_tests nomad_mapping nomad_trial nomad_convert mapping_tests trial_tests nomad_controller_core controller_node controller_ros_tests gui_server nomad_gui_preview gui_http_tests thermal_guard_tests stop_output_tests stop_load_estimator_tests motor_output_tests
               planning_speed_feedback_tests vesc_telemetry_tests field_diagnostics_tests slip_monitor_tests planning_start_gate_tests
               planning_supervisor_tests planning_tests steering_record_tests stability_tests manual_reverse_tests
               test_module_pause_contract rpm_floor_ros_tests log_line_tests manual_session_guard_tests driver_graph_tests
               planning_config_tests)
  if(TARGET ${target})
    if(MSVC)
      target_compile_options(${target} PRIVATE /W4 /utf-8)
    else()
      target_compile_options(${target} PRIVATE -Wpedantic)
    endif()
  endif()
endforeach()

if(NOMAD_BUILD_ROS2)
  ament_package()
endif()
