cmake_minimum_required(VERSION 3.8)
project(rover_bringup)

find_package(ament_cmake REQUIRED)

# Install Python node into lib/rover_bringup
install(PROGRAMS
  scripts/rover_master_node.py
  scripts/semantic_nav2_advisor.py
  scripts/rover_web_node.py
  scripts/radar_node.py
  scripts/yolo_camera_node.py
  scripts/rover_autonomy_node.py
  scripts/rover_escape.py
  scripts/scan_filter_node.py
  scripts/rover_guard.py
  scripts/steer_guard_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# The radar driver lives in the repo's radar/ (shared with the desktop viewer); radar_node imports it
install(PROGRAMS ${CMAKE_CURRENT_SOURCE_DIR}/../../../radar/ld2450.py DESTINATION lib/${PROJECT_NAME})

# Install the web GUI (repo root rover_gui/) so rover_web_node can serve it.
# Build with --symlink-install and page edits show up without rebuilding.
set(ROVER_GUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../rover_gui)
if(EXISTS ${ROVER_GUI_DIR}/index.html)
  install(DIRECTORY ${ROVER_GUI_DIR}/ DESTINATION share/${PROJECT_NAME}/rover_gui)
else()
  message(WARNING "rover_gui/ not found next to ros2_ws; the web GUI will not be installed")
endif()

# Install launch and config directories into share/rover_bringup
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

