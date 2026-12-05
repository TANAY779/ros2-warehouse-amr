cmake_minimum_required(VERSION 3.8)
project(warehouse_navigation)

find_package(ament_cmake REQUIRED)

# maps/ holds the saved warehouse map and its README. The README is always there, so the
# folder installs even before a map has been saved. behavior_trees/ holds Nav2's trees as this
# robot runs them; navigation.launch.py gives bt_navigator their installed paths. masks/ holds
# the keepout and speed masks of the costmap filters, which `ros2 run warehouse_layout
# generate` writes from layout.yaml (committed, like the world); the mask servers load them.
install(
  DIRECTORY behavior_trees config launch maps masks
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
