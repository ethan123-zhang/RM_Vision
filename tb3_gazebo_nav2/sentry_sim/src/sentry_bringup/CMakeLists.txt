cmake_minimum_required(VERSION 3.8)
project(sentry_bringup)

find_package(ament_cmake REQUIRED)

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
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()