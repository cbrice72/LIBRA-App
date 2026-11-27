################################################################################
# @file   CMakeLists.txt
# @brief  Actuators module CMakeLists file.
#
# @author Christian Brice
################################################################################

# ========================= ACTUATORS =========================

# Check whether the third-party directories are defined
if(LIBRA_VERSION EQUAL 2 AND NOT DEFINED EPOS_DIR)
    message(
        FATAL_ERROR
            "EPOS_DIR is not defined! Set it in your root CMakeLists.txt as a cached variable"
    )
endif()

if(NOT DEFINED HEBI_DIR)
    message(
        FATAL_ERROR
            "HEBI_DIR is not defined! Set it in your root CMakeLists.txt as a cached variable"
    )
endif()

# Create and configure the module
set(SRC_FILES
    # Actuator Template
    ${CMAKE_CURRENT_SOURCE_DIR}/abstract_actuator_thread.h
    # HEBI
    ${CMAKE_CURRENT_SOURCE_DIR}/hebi_thread.h
    ${CMAKE_CURRENT_SOURCE_DIR}/hebi_thread.cpp
)

if(LIBRA_VERSION EQUAL 2)
    list(
        APPEND
        SRC_FILES
        # EPOS (Maxon)
        ${CMAKE_CURRENT_SOURCE_DIR}/epos_thread.h
        ${CMAKE_CURRENT_SOURCE_DIR}/epos_thread.cpp
    )
endif()

qt_add_library(actuators STATIC ${SRC_FILES})

# Ensure this module packages the necessary headers
target_include_directories(
    actuators
    # HEBI
    PUBLIC ${HEBI_INCLUDE_DIRS}
    # Make this directory available to consumers
    INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}
)

# Tell the linker which libraries to link against
target_link_libraries(
    actuators
    # Project
    PUBLIC common logger util
    # Qt
    PUBLIC Qt${QT_VERSION_MAJOR}::Core
    # HEBI
    PRIVATE hebi hebic++ m pthread
)

if(LIBRA_VERSION EQUAL 2)
    # Additional includes and libraries for the EPOS actuator
    target_include_directories(
        actuators
        # EPOS (Maxon)
        PUBLIC ${EPOS_INCLUDE_DIRS}
    )

    target_link_libraries(
        actuators
        # EPOS (Maxon)
        PRIVATE -lEposCmd
    )
endif()

if(LIBRA_VERSION EQUAL 2)
    # HebiThread is provided a motion controller to use
    target_link_libraries(actuators PUBLIC motion_controller)
endif()

if(BUILD_WITH_ROS2)
    # Additional includes and libraries for ROS2 integration
    ament_target_dependencies(actuators PUBLIC rclcpp sensor_msgs)
endif()
