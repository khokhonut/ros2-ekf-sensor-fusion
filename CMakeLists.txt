cmake_minimum_required(VERSION 3.16)
project(ekf_fusion CXX)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(ekf_node src/ekf_node.cpp)
target_include_directories(ekf_node PRIVATE include)
target_link_libraries(ekf_node rclcpp::rclcpp tf2_ros::tf2_ros Eigen3::Eigen
  ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS} ${std_msgs_TARGETS})

add_executable(wheel_noise_node src/wheel_noise_node.cpp)
target_link_libraries(wheel_noise_node rclcpp::rclcpp ${nav_msgs_TARGETS})

install(TARGETS ekf_node wheel_noise_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/plot_drift.py scripts/run_trial.sh DESTINATION lib/${PROJECT_NAME})
ament_package()
