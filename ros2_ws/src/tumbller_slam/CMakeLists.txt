cmake_minimum_required(VERSION 3.16)
project(tumbller_slam)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(slam_toolbox REQUIRED)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)

ament_package()
