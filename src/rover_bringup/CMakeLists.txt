cmake_minimum_required(VERSION 3.8)
project(rover_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install Python package
ament_python_install_package(${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  rover_bringup/teleop_keyboard.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME teleop_keyboard
)

# Install launch files
install(DIRECTORY
  launch
  config
  scripts
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README.md
  SAR_DEMO_GUIDE.md
  SAR_AUTONAV_RUNBOOK.md
  SAR_AUTONAV_TEST_MATRIX.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
