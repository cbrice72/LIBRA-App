################################################################################
# @file   CMakeLists.txt
# @brief  Project UI panels (main window areas) CMakeLists file.
#
# @author Christian Brice
################################################################################

# Specify subdirectory files for use by parent CMakeLists.txt
set(PANEL_SOURCE
    # Camera Feed and Controls
    ${CMAKE_CURRENT_SOURCE_DIR}/camera_panel.h
    ${CMAKE_CURRENT_SOURCE_DIR}/camera_panel.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/camera_panel.ui
    # Diagnostics Tabs
    ${CMAKE_CURRENT_SOURCE_DIR}/diagnostics_panel.h
    ${CMAKE_CURRENT_SOURCE_DIR}/diagnostics_panel.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/diagnostics_panel.ui
    PARENT_SCOPE
)
