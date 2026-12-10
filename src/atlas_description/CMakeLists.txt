cmake_minimum_required(VERSION 3.8)
project(atlas_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes_v3 materials rviz launch sdf scripts robots
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/control_atlas.py
    scripts/atlas_walk.py
    scripts/atlas_walker_node.py
    scripts/launch_sim.sh
    scripts/launch_sim_rviz.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
