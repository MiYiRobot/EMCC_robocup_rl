cmake_minimum_required(VERSION 3.8)
project(gamepad_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)

# 消息：gamepad_driver/msg/Gamepad
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Gamepad.msg"
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# 手柄驱动库：读 evdev、按内核驱动选映射表（不依赖 ROS）
add_library(${PROJECT_NAME}_lib SHARED src/gamepad_driver.cpp)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_lib Threads::Threads)

# 测试节点：发布 /gamepad，打印按下的按键和摇杆
add_executable(gamepad_test_node src/gamepad_test_node.cpp)
target_link_libraries(gamepad_test_node ${PROJECT_NAME}_lib "${cpp_typesupport_target}")
ament_target_dependencies(gamepad_test_node rclcpp std_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}_lib
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS gamepad_test_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

# 让其他功能包可以 find_package(gamepad_driver) 后链接驱动库、使用消息
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Threads rosidl_default_runtime)

ament_package()
