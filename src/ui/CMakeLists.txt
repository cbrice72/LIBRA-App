################################################################################
# @file   CMakeLists.txt
# @brief  Project user interface (UI) CMakeLists file.
#
# @author Christian Brice
################################################################################

# Add UI modules
add_subdirectory(dialogs)  # open_serial_dialog, prompt_dialog, reactive_cw_dialog, [open_epos_dialog]
add_subdirectory(main_window)  # UI_SOURCE
add_subdirectory(panels)  # PANEL_SOURCE

# Propagate source files upstream
set(UI_SOURCE
    ${UI_SOURCE}
    PARENT_SCOPE
)
set(PANEL_SOURCE
    ${PANEL_SOURCE}
    PARENT_SCOPE
)
