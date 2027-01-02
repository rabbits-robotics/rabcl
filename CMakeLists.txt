cmake_minimum_required(VERSION 3.8)

# ソースの一覧。ESP-IDF のコンポーネントと ament のライブラリで同じものを使う
set(RABCL_SRCS
  src/component/bno055.cpp
  src/component/can_motor_base.cpp
  src/component/damiao_motor.cpp
  src/component/jga25_370.cpp
  src/component/ld_20mg.cpp
  src/component/lk_motor.cpp
  src/component/lsm6ds3tr_c.cpp
  src/component/st3215.cpp
  src/controller/angle_pid.cpp
  src/controller/angle_rate.cpp
  src/controller/attitude_filter.cpp
  src/controller/body_attitude.cpp
  src/controller/body_posture.cpp
  src/controller/leg_linkage.cpp
  src/controller/command_watchdog.cpp
  src/controller/feeder.cpp
  src/controller/jam_recovery.cpp
  src/controller/gimbal.cpp
  src/controller/leg_damper.cpp
  src/controller/leg_suspension.cpp
  src/controller/motion_sequence.cpp
  src/controller/neck_controller.cpp
  src/controller/omni_chassis.cpp
  src/controller/omni_drive.cpp
  src/controller/pd_gravity_ff.cpp
  src/controller/view_target.cpp
  src/controller/wheel_ramp.cpp
  src/interface/can.cpp
  src/interface/uart.cpp
  src/monitor/joint_monitor.cpp
  src/protocol/parser.cpp
  src/protocol/protocol.cpp
  src/sequence/feeder_sequence.cpp
  src/utils/duration_meter.cpp
  src/utils/response_meter.cpp
  src/utils/utils.cpp
)

# ESP-IDF のコンポーネントとして（ファームの components/rabcl に submodule で置いて）ビルドする場合
if(ESP_PLATFORM)
  idf_component_register(
    SRCS ${RABCL_SRCS}
    INCLUDE_DIRS include)
  return()
endif()

project(rabcl)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

add_library(rabcl SHARED ${RABCL_SRCS})

target_include_directories(rabcl PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS
  rabcl
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_dependencies(ament_cmake)
ament_export_include_directories(include)
ament_export_libraries(rabcl)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_utils test/test_utils.cpp)
  target_link_libraries(test_utils rabcl)

  ament_add_gtest(test_omni_drive test/test_omni_drive.cpp)
  target_link_libraries(test_omni_drive rabcl)

  ament_add_gtest(test_uart test/test_uart.cpp)
  target_link_libraries(test_uart rabcl)

  ament_add_gtest(test_can test/test_can.cpp)
  target_link_libraries(test_can rabcl)

  ament_add_gtest(test_motor test/test_motor.cpp)
  target_link_libraries(test_motor rabcl)

  ament_add_gtest(test_joint_monitor test/test_joint_monitor.cpp)
  target_link_libraries(test_joint_monitor rabcl)

  ament_add_gtest(test_neck_controller test/test_neck_controller.cpp)
  target_link_libraries(test_neck_controller rabcl)

  ament_add_gtest(test_omni_chassis test/test_omni_chassis.cpp)
  target_link_libraries(test_omni_chassis rabcl)

  ament_add_gtest(test_leg_suspension test/test_leg_suspension.cpp)
  target_link_libraries(test_leg_suspension rabcl)

  ament_add_gtest(test_feeder_sequence test/test_feeder_sequence.cpp)
  target_link_libraries(test_feeder_sequence rabcl)

  ament_add_gtest(test_joint_stop test/test_joint_stop.cpp)
  target_link_libraries(test_joint_stop rabcl)

  ament_add_gtest(test_bno055 test/test_bno055.cpp)
  target_link_libraries(test_bno055 rabcl)

  ament_add_gtest(test_jga25_370 test/test_jga25_370.cpp)
  target_link_libraries(test_jga25_370 rabcl)

  ament_add_gtest(test_ld_20mg test/test_ld_20mg.cpp)
  target_link_libraries(test_ld_20mg rabcl)

  ament_add_gtest(test_pd_gravity_ff test/test_pd_gravity_ff.cpp)
  target_link_libraries(test_pd_gravity_ff rabcl)

  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol rabcl)

  ament_add_gtest(test_body_posture test/test_body_posture.cpp)
  target_link_libraries(test_body_posture rabcl)
  ament_add_gtest(test_leg_linkage test/test_leg_linkage.cpp)
  target_link_libraries(test_leg_linkage rabcl)
  ament_add_gtest(test_st3215 test/test_st3215.cpp)
  target_link_libraries(test_st3215 rabcl)

  ament_add_gtest(test_leg_damper test/test_leg_damper.cpp)
  target_link_libraries(test_leg_damper rabcl)

  ament_add_gtest(test_angle_pid test/test_angle_pid.cpp)
  target_link_libraries(test_angle_pid rabcl)

  ament_add_gtest(test_feeder test/test_feeder.cpp)
  target_link_libraries(test_feeder rabcl)
  ament_add_gtest(test_jam_recovery test/test_jam_recovery.cpp)
  target_link_libraries(test_jam_recovery rabcl)

  ament_add_gtest(test_body_attitude test/test_body_attitude.cpp)
  target_link_libraries(test_body_attitude rabcl)

  ament_add_gtest(test_gimbal test/test_gimbal.cpp)
  target_link_libraries(test_gimbal rabcl)

  ament_add_gtest(test_view_target test/test_view_target.cpp)
  target_link_libraries(test_view_target rabcl)

  ament_add_gtest(test_command_watchdog test/test_command_watchdog.cpp)
  target_link_libraries(test_command_watchdog rabcl)

  ament_add_gtest(test_axis_map test/test_axis_map.cpp)
  target_link_libraries(test_axis_map rabcl)

  ament_add_gtest(test_lsm6ds3tr_c test/test_lsm6ds3tr_c.cpp)
  target_link_libraries(test_lsm6ds3tr_c rabcl)

  ament_add_gtest(test_attitude_filter test/test_attitude_filter.cpp)
  target_link_libraries(test_attitude_filter rabcl)

  ament_add_gtest(test_wheel_ramp test/test_wheel_ramp.cpp)
  target_link_libraries(test_wheel_ramp rabcl)

  ament_add_gtest(test_angle_rate test/test_angle_rate.cpp)
  target_link_libraries(test_angle_rate rabcl)

  ament_add_gtest(test_motion_sequence test/test_motion_sequence.cpp)
  target_link_libraries(test_motion_sequence rabcl)

  ament_add_gtest(test_duration_meter test/test_duration_meter.cpp)
  target_link_libraries(test_duration_meter rabcl)

  ament_add_gtest(test_response_meter test/test_response_meter.cpp)
  target_link_libraries(test_response_meter rabcl)
endif()

ament_package()
