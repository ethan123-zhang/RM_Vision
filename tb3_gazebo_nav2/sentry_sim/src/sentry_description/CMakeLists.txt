cmake_minimum_required(VERSION 3.8)
project(sentry_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

# 任务 3.1: 对方场景车模型（scenario_car.py 从 share/sentry_description/models/ 读）
install(DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()