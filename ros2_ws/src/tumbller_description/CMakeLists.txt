cmake_minimum_required(VERSION 3.8)
project(tumbller_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install URDF files
install(DIRECTORY urdf/
  DESTINATION share/tumbller_description/urdf
  FILES_MATCHING PATTERN "*.xacro" PATTERN "*.urdf")

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/tumbller_description/launch
  FILES_MATCHING PATTERN "*.py" PATTERN "*.launch")

ament_package()
