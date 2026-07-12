cmake_minimum_required(VERSION 3.16)
project(uav_usv_networking)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/mock_fleet_member.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mock_fleet_member
)

install(PROGRAMS
  scripts/fleet_registry.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME fleet_registry
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
