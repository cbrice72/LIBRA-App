################################################################################
# @file   CMakeLists.txt
# @brief  Trajectory module CMakeLists file.
#
# @author Christian Brice
################################################################################

# Declare module dependencies
set(QT_PACKAGES Core)
find_package(QT NAMES Qt6 REQUIRED COMPONENTS ${QT_PACKAGES})
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS ${QT_PACKAGES})

# Create and configure the module
qt_add_library(
    trajectory
    STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/trajectory_csv.h
    ${CMAKE_CURRENT_SOURCE_DIR}/trajectory_csv.cpp
)

target_include_directories(
    trajectory
    # Make this directory available to consumers
    INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}
)

# Tell the linker which libraries to link against
target_link_libraries(
    trajectory
    # Project
    PUBLIC common logger
    # Qt
    PUBLIC Qt${QT_VERSION_MAJOR}::Core
)
