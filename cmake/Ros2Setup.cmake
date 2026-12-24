################################################################################
# @file   Ros2Setup.cmake
# @brief  CMake module for validating and loading ROS2 dependencies.
#
# @author Christian Brice
################################################################################

# ========================= VALIDATION =========================

if(NOT DEFINED ENV{AMENT_PREFIX_PATH})
    message(
        FATAL_ERROR
            "AMENT_PREFIX_PATH is not set; ROS2 environment was not sourced.\n"
            "Run: source /opt/ros/<distro>/setup.bash"
    )
endif()

if(NOT "$ENV{ROS_VERSION}" STREQUAL "2")
    message(
        FATAL_ERROR "ROS_VERSION is not 2 — no valid ROS2 installation found."
    )
endif()

# ========================= DEPENDENCIES =========================

# Core libraries
set(ROS_CORE_PACKAGES
    ament_cmake
    rclcpp
    rcutils
    rmw_implementation
    rosidl_default_generators
)

foreach(PKG ${ROS_CORE_PACKAGES})
    find_package(${PKG} REQUIRED)
endforeach()

# Messages and interfaces
set(ROS_MSG_PACKAGES
    builtin_interfaces
    std_msgs
    sensor_msgs
    libra_interfaces # LIBRA-ROS2-Tools
)

foreach(PKG ${ROS_MSG_PACKAGES})
    find_package(${PKG} REQUIRED)
endforeach()

# Robot model and transforms (TopViewWidget)
set(ROS_MODEL_PACKAGES
    ament_index_cpp
    tf2
    tf2_ros
    urdf
)

foreach(PKG ${ROS_MODEL_PACKAGES})
    find_package(${PKG} REQUIRED)
endforeach()

find_package(Qhull REQUIRED) # outlines of link meshes
