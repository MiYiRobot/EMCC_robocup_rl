cmake_minimum_required(VERSION 3.8)
project(ht_fdcan_motor)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gamepad_driver REQUIRED)

# 电机驱动库：协议组帧/解析、fdcanusb 串口、单电机、一拖多、管理器
add_library(${PROJECT_NAME} SHARED
  src/protocol.cpp
  src/fdcanusb_port.cpp
  src/ht_motor.cpp
  src/motor_many.cpp
  src/motor_manager.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} rclcpp)

# 测试节点：状态读取、速度控制
add_executable(motor_test_node src/motor_test_node.cpp)
target_link_libraries(motor_test_node ${PROJECT_NAME})
ament_target_dependencies(motor_test_node rclcpp)

# 遥控器测试节点：订阅 /gamepad，一拖多运控测试 13 个电机
add_executable(gamepad_motor_test_node src/gamepad_motor_test_node.cpp)
target_link_libraries(gamepad_motor_test_node ${PROJECT_NAME})
ament_target_dependencies(gamepad_motor_test_node rclcpp gamepad_driver)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS motor_test_node gamepad_motor_test_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

# 让其他功能包可以 find_package(ht_fdcan_motor) 后链接本库
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp)

ament_package()
