cmake_minimum_required(VERSION 3.8)
project(hiwonder_imu)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

# IMU 驱动库：串口读取、帧解析、数据配对（不依赖 ROS）
add_library(${PROJECT_NAME} SHARED src/imu_driver.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} Threads::Threads)

# 测试节点：发布 /imu/data_raw、/imu/status，打印姿态角
add_executable(imu_test_node src/imu_test_node.cpp)
target_link_libraries(imu_test_node ${PROJECT_NAME})
ament_target_dependencies(imu_test_node rclcpp sensor_msgs std_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS imu_test_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

# 让其他功能包可以 find_package(hiwonder_imu) 后链接本库
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Threads)

ament_package()
