cmake_minimum_required(VERSION 3.22)
project(finenav_simulator)

set(CMAKE_CXX_STANDARD 20)

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif ()

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies(REQUIRED xacro)

ament_auto_add_executable(sim_publishers_node
        src/sim_publishers_node.cpp
        src/sim_trajectory_publisher.cpp
        src/sim_map_to_odom_publisher.cpp
        src/sim_gazebo_sensor_tf_publisher.cpp
)

# Gazebo resolves model://fine_robot through the installed model directory.
set(MODEL_DIR "models/fine_robot")
set(LIDAR_MESH "lidar_support_tri_prism.obj")

xacro_add_xacro_file(resource/robot/model.sdf.xacro "${MODEL_DIR}/model.sdf"
    REMAP "lidar_support_mesh_uri:=model://fine_robot/meshes/${LIDAR_MESH}"
    OUTPUT MODEL_SDF
)
add_custom_target(generate_robot_model ALL DEPENDS "${MODEL_SDF}")

install(FILES "${MODEL_SDF}" "${MODEL_DIR}/model.config"
    DESTINATION "share/${PROJECT_NAME}/${MODEL_DIR}"
)
install(FILES "resource/robot/meshes/${LIDAR_MESH}"
    DESTINATION "share/${PROJECT_NAME}/${MODEL_DIR}/meshes"
)

ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in"
  "${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.sh.in"
)

ament_auto_package(
  INSTALL_TO_SHARE
        launch
        resource
        config
        rviz
        scripts
)
