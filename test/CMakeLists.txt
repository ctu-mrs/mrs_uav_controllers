find_package(ament_cmake_gtest REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(launch_testing_ament_cmake REQUIRED)

function(add_ros_isolated_launch_test path)
  set(RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
  add_launch_test("${path}" RUNNER "${RUNNER}" ${ARGN})
endfunction()

set(TEST_TARGET_DEPENDENCIES
  rclcpp::rclcpp
  mrs_lib::mrs_lib
  ${mrs_msgs_TARGETS}
  mrs_uav_testing::mrs_uav_testing
)

add_subdirectory(./failsafe_controller)

add_subdirectory(./modalities)
