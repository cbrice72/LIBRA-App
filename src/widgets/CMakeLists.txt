################################################################################
# @file   CMakeLists.txt
# @brief  Project widgets CMakeLists file.
#
# @author Christian Brice
################################################################################

# Specify subdirectory files for use by parent CMakeLists.txt
set(WIDGET_SOURCE
    # Fluid Tank Visualization
    ${CMAKE_CURRENT_SOURCE_DIR}/tank_widget.h
    ${CMAKE_CURRENT_SOURCE_DIR}/tank_widget.cpp
    # Sideways Collapsible Section
    ${CMAKE_CURRENT_SOURCE_DIR}/collapsible_column.h
    ${CMAKE_CURRENT_SOURCE_DIR}/collapsible_column.cpp
    # Scrolling Line Graph
    ${CMAKE_CURRENT_SOURCE_DIR}/line_graph_widget.h
    ${CMAKE_CURRENT_SOURCE_DIR}/line_graph_widget.cpp
    # 2D Dot Plot
    ${CMAKE_CURRENT_SOURCE_DIR}/dot_plot_widget.h
    ${CMAKE_CURRENT_SOURCE_DIR}/dot_plot_widget.cpp
)

if(BUILD_WITH_ROS2)
    # Top-Down Robot View
    list(APPEND WIDGET_SOURCE
        ${CMAKE_CURRENT_SOURCE_DIR}/top_view_widget.h
        ${CMAKE_CURRENT_SOURCE_DIR}/top_view_widget.cpp
    )
endif()

# Propagate changes (only necessary if WIDGET_SOURCE is appended to after creation)
set(WIDGET_SOURCE
    ${WIDGET_SOURCE}
    PARENT_SCOPE
)
