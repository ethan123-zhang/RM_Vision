cmake_minimum_required(VERSION 3.8)
project(sentry_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_mppi_controller REQUIRED)

install(DIRECTORY launch config bt
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/verify_s1a.py
  scripts/verify_s1b.py
  scripts/safety_scan_relay.py
  scripts/omni_cmd_adapter.py
  # 任务 3: 双车入口的场景控制与任务层
  scripts/scenario_car.py
  scripts/two_car_mission.py
  # 任务 4: 旋转许可（小陀螺的安全判据来源）+ 静态地图直发
  scripts/spin_permit.py
  scripts/static_map_publisher.py
  # 任务 5: 独立观测云台（camera:=true 时的地图系固定方向保持）
  scripts/observation_gimbal.py
  DESTINATION lib/${PROJECT_NAME}
)

# 任务 4.3: MPPI 小陀螺 critic（pluginlib 插件；类名必须在 mppi::critics 命名空间）
add_library(spin_rate_critic SHARED src/spin_rate_critic.cpp)
target_include_directories(spin_rate_critic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(spin_rate_critic
  rclcpp pluginlib std_msgs nav2_mppi_controller
)
install(TARGETS spin_rate_critic
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
pluginlib_export_plugin_description_file(nav2_mppi_controller spin_critics.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_spin_rate_critic test/test_spin_rate_critic.cpp)
  target_include_directories(test_spin_rate_critic PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

ament_package()