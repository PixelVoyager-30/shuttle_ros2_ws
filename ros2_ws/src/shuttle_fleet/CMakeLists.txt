cmake_minimum_required(VERSION 3.5)
project(shuttle_fleet)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(shuttle_msgs REQUIRED)
find_package(Threads REQUIRED)

include_directories(include)

# 正式多车同层同步节点（本机 UDP 收车态 -> ROS 2 同层发布/订阅 -> 本机 HTTP/JSON 供 Web）
add_executable(fleet_node
  src/fleet_node.cpp
)
ament_target_dependencies(fleet_node
  rclcpp
  shuttle_msgs
)
target_link_libraries(fleet_node
  Threads::Threads
)

# 虚拟车测试节点（单机模拟多台同层/异层穿梭车及 PES/车端双色轨迹）
add_executable(mock_shuttle_node
  src/mock_shuttle_node.cpp
)
ament_target_dependencies(mock_shuttle_node
  rclcpp
  shuttle_msgs
)

install(TARGETS
  fleet_node
  mock_shuttle_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY
  web/
  DESTINATION share/${PROJECT_NAME}/web
)

ament_package()
