cmake_minimum_required(VERSION 3.10.2 FATAL_ERROR)

project(avoid_wall)

# Change gz-transport13 if your version differs
# Check with: dpkg -l | grep gz-transport
find_package(gz-transport13 REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(${OpenCV_INCLUDE_DIRS})

# ── Task 1 : LiDAR obstacle avoidance ────────────────────────────
if(EXISTS "${CMAKE_SOURCE_DIR}/lidar_node.cc")
    add_executable(lidar_node lidar_node.cc)
    target_link_libraries(lidar_node
        gz-transport13::gz-transport13
    )
endif()

# ── Task 2 : Camera red-line follower ────────────────────────────
if(EXISTS "${CMAKE_SOURCE_DIR}/camera_node.cc")
    add_executable(camera_node camera_node.cc)
    target_link_libraries(camera_node
        gz-transport13::gz-transport13
        ${OpenCV_LIBS}
    )
endif()

# ── Task 3 : ArUco + red-line follower ───────────────────────────
if(EXISTS "${CMAKE_SOURCE_DIR}/camera_aruco_node.cc")
    add_executable(camera_aruco_node camera_aruco_node.cc)
    target_link_libraries(camera_aruco_node
        gz-transport13::gz-transport13
        ${OpenCV_LIBS}
    )
endif()
