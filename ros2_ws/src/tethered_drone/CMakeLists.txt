cmake_minimum_required(VERSION 3.8)
project(tethered_drone)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp      REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs   REQUIRED)
find_package(Eigen3 REQUIRED)

# ── C++ node ──────────────────────────────────────────────────────────────────
add_executable(robot_controller_node src/robot_controller_node.cpp)

target_include_directories(robot_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_features(robot_controller_node PUBLIC cxx_std_17)

ament_target_dependencies(robot_controller_node
  rclcpp
  geometry_msgs
  sensor_msgs)

# ── install ───────────────────────────────────────────────────────────────────
install(TARGETS robot_controller_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/request_streams.py scripts/car_teleop.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch urdf config
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

add_executable(tethered_drone_node
  src/tethered_drone_node.cpp
  src/winch_supervisor.cpp
  src/relative_state_estimator.cpp
)

target_include_directories(tethered_drone_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_features(tethered_drone_node PUBLIC cxx_std_17)

ament_target_dependencies(tethered_drone_node
  rclcpp
  rcl_interfaces
  tf2
  tf2_geometry_msgs
  geometry_msgs
  mavros_msgs
  nav_msgs
  std_msgs)

target_link_libraries(tethered_drone_node Eigen3::Eigen)

install(TARGETS tethered_drone_node
  DESTINATION lib/${PROJECT_NAME})

add_executable(car_dead_reckoning_node src/car_dead_reckoning_node.cpp)
target_include_directories(car_dead_reckoning_node PRIVATE include)
target_compile_features(car_dead_reckoning_node PRIVATE cxx_std_17)
ament_target_dependencies(car_dead_reckoning_node rclcpp rcl_interfaces nav_msgs)
install(TARGETS car_dead_reckoning_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_car_dead_reckoning test/test_car_dead_reckoning.cpp)
  target_include_directories(test_car_dead_reckoning PRIVATE include)
  target_compile_features(test_car_dead_reckoning PRIVATE cxx_std_17)
  ament_target_dependencies(test_car_dead_reckoning nav_msgs)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_relative_state_estimator test/test_relative_state_estimator.py
    TIMEOUT 30
    ENV "RELATIVE_EKF_NODE=$<TARGET_FILE:tethered_drone_node>" "PYTHONNOUSERSITE=1")
  ament_add_gtest(test_relative_state_ekf test/test_relative_state_ekf.cpp)
  target_include_directories(test_relative_state_ekf PRIVATE include)
  target_compile_features(test_relative_state_ekf PRIVATE cxx_std_17)
  target_link_libraries(test_relative_state_ekf Eigen3::Eigen)
  add_executable(tune_yaw_controller EXCLUDE_FROM_ALL test/tune_yaw_controller.cpp)
  target_include_directories(tune_yaw_controller PRIVATE include)
  target_compile_features(tune_yaw_controller PRIVATE cxx_std_17)
  ament_add_gtest(test_yaw_controller test/test_yaw_controller.cpp)
  target_include_directories(test_yaw_controller PRIVATE include)
  target_compile_features(test_yaw_controller PRIVATE cxx_std_17)
  ament_add_gtest(test_car_state_predictor test/test_car_state_predictor.cpp)
  target_include_directories(test_car_state_predictor PRIVATE include)
  target_compile_features(test_car_state_predictor PRIVATE cxx_std_17)
  ament_target_dependencies(test_car_state_predictor
    rclcpp rcl_interfaces tf2 tf2_geometry_msgs geometry_msgs nav_msgs std_msgs)
  ament_add_gtest(test_winch_controller test/test_winch_controller.cpp)
  target_include_directories(test_winch_controller PRIVATE include)
  target_compile_features(test_winch_controller PRIVATE cxx_std_17)
endif()

ament_package()
