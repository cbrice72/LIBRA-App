################################################################################
# @file   CMakeLists.txt
# @brief  Project source root CMakeLists file.
#
# @author Christian Brice
################################################################################

# ========================= SETUP =========================

# Set common variables
set(RESOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/ui/res")

# Collect project source files
add_subdirectory(ui) # UI_SOURCE, PANEL_SOURCE, various dialogs
add_subdirectory(widgets) # WIDGET_SOURCE

# Validation
if(NOT DEFINED UI_SOURCE
   OR NOT DEFINED PANEL_SOURCE
   OR NOT DEFINED WIDGET_SOURCE
)
    message(
        FATAL_ERROR
            "One or more required source variables are undefined! Check if subdirectories were built correctly"
    )
endif()

set(PROJECT_SOURCE
    ${CMAKE_CURRENT_SOURCE_DIR}/main.cpp
    ${UI_SOURCE}
    ${PANEL_SOURCE}
    ${WIDGET_SOURCE}
)

# ========================= LIBRA APP GUI =========================

# Create the GUI application target
qt_add_executable(libra_app_qt MANUAL_FINALIZATION ${PROJECT_SOURCE})

# Ensure it has access to the necessary headers
target_include_directories(
    libra_app_qt
    PRIVATE ${CMAKE_SOURCE_DIR}/src
            ${RESOURCE_DIR}
)

# Tell the linker which libraries to link against
set(LIBRA_LIBRARIES
    actuators
    arduino_manager
    camera_manager
    common
    logger
    trajectory
    util
)
if(LIBRA_VERSION EQUAL 2)
    list(APPEND LIBRA_LIBRARIES motion_controller)
endif()

set(LIBRA_DIALOGS open_serial_dialog prompt_dialog reactive_cw_dialog)
if(LIBRA_VERSION EQUAL 2)
    list(APPEND LIBRA_DIALOGS open_epos_dialog)
endif()

target_link_libraries(
    libra_app_qt
    # Project
    PRIVATE ${LIBRA_LIBRARIES}
    PRIVATE ${LIBRA_DIALOGS}
    # Qt
    PRIVATE Qt${QT_VERSION_MAJOR}::Core
    PRIVATE Qt${QT_VERSION_MAJOR}::Gui
    # ~~~
    # Compilation breaks if Multimedia and MultimediaWidgets aren't linked to
    # the main executable, even though they're only needed by camera_manager.
    # Why does this happen? I don't know. I'm tired.
    # ~~~
    PRIVATE Qt${QT_VERSION_MAJOR}::Multimedia
    PRIVATE Qt${QT_VERSION_MAJOR}::MultimediaWidgets
    PRIVATE Qt${QT_VERSION_MAJOR}::Widgets
)

if(BUILD_WITH_ROS2)
    # ROS2 nodes owned by the UI (mocked joints, diagnostics, robot view)
    ament_target_dependencies(
        libra_app_qt
        PUBLIC
        rclcpp
        sensor_msgs
        std_msgs
        libra_interfaces
        ament_index_cpp
        tf2
        tf2_ros
        urdf
    )
    target_link_libraries(
        libra_app_qt
        # Robot view link outlines
        PRIVATE Qhull::qhullcpp
        PRIVATE Qhull::qhull_r
    )
endif()

# Specify platform-specific properties
# cmake-format: off
set_target_properties(
    libra_app_qt
    PROPERTIES OUTPUT_NAME "libra_app"
               RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
               ${BUNDLE_ID_OPTION}
               MACOSX_BUNDLE_BUNDLE_VERSION "${PROJECT_VERSION}"
               MACOSX_BUNDLE_SHORT_VERSION_STRING "${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}"
               MACOSX_BUNDLE TRUE
               WIN32_EXECUTABLE TRUE
)
# cmake-format: on

# ~~~
# Define GUI target properties for Android with Qt 6 as:
#   set_target_properties(libra_app_qt
#       APPEND PROPERTY
#       QT_ANDROID_PACKAGE_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/android
#   )
# For more information, see https://doc.qt.io/qt-6/qt-add-executable.html#target-creation
# ~~~

# Install the application
install(
    TARGETS libra_app_qt
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

add_custom_command(
    # copy runtime config files to output dir (replace existing)
    TARGET libra_app_qt
    POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E rm -rf
            $<TARGET_FILE_DIR:libra_app_qt>/${CMAKE_INSTALL_BINDIR}/shared
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${LIBRA_SHARED}
            $<TARGET_FILE_DIR:libra_app_qt>/${CMAKE_INSTALL_BINDIR}/shared
)

qt_finalize_executable(libra_app_qt)
