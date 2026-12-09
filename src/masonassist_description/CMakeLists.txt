cmake_minimum_required(VERSION 3.8)
project(masonassist_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
install(
  DIRECTORY
    urdf
    meshes
    launch
    config
    worlds
    maps
    models
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/odom_to_tf_broadcaster.py
    scripts/scan_frame_fix.py
    scripts/simple_obstacle_avoidance.py
    scripts/vfh_plus_node.py
    scripts/safety_supervisor.py
    scripts/odom_drift.py
    scripts/map_pose_publisher.py
    scripts/localization_monitor.py
    scripts/battery_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

# vfh_plus_node.py imports vfh_plus_core.py directly (not installed as a
# separate executable) - install it alongside so the import resolves from
# the installed lib/ directory the same way it does from source.
install(
  FILES
    scripts/vfh_plus_core.py
    scripts/safety_supervisor_core.py
    scripts/odom_drift_core.py
    scripts/payload_model.py
    scripts/robot_config.py
    scripts/safety_zones.py
    scripts/site_model.py
    scripts/site_config.py
    scripts/localization_monitor_core.py
    scripts/drop_guard.py
    scripts/battery_core.py
    scripts/worker_mover.py
  DESTINATION lib/${PROJECT_NAME}
)
