get_filename_component(TEST_NAME "${CMAKE_CURRENT_SOURCE_DIR}" NAME)

set(CONTROLLERS
  se3
  mpc
  )

set(MODALITIES
  actuators
  control_group
  attitude_rate
  attitude
  acceleration_hdg_rate
  acceleration_hdg
  velocity_hdg_rate
  velocity_hdg
  position
  )

add_executable(test_${TEST_NAME}
  test.cpp
  )

target_link_libraries(test_${TEST_NAME}
  rclcpp::rclcpp
  mrs_lib::mrs_lib
  ${mrs_msgs_TARGETS}
  mrs_uav_testing::mrs_uav_testing
  )

install(TARGETS
  test_${TEST_NAME}
  DESTINATION lib/${PROJECT_NAME}
  )

foreach(CONTROLLER ${CONTROLLERS})

  foreach(MODALITY ${MODALITIES})

    add_ros_isolated_launch_test(test.py
      TIMEOUT 300
      TARGET "${TEST_NAME}_${CONTROLLER}_${MODALITY}"
      ARGS "controller:=${CONTROLLER}" "modality:=${MODALITY}"
    )

  endforeach()

endforeach()
