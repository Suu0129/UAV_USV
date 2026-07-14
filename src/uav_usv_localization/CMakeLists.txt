cmake_minimum_required(VERSION 3.16)
project(uav_usv_localization)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/mock_lidar_tracker.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mock_lidar_tracker
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
