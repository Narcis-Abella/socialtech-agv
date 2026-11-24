cmake_minimum_required(VERSION 3.8)
project(socialtech_tablet)
find_package(ament_cmake REQUIRED)
# scripts/ is installed flat under lib/ (the nodes import their cores next to them and are started by path from the launch files, as socialtech_bringup's).
install(DIRECTORY scripts/ DESTINATION lib/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)
ament_package()
