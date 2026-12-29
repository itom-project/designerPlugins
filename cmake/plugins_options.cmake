# Column of the plugin table below that is used for this build:
# 1 = Win, 2 = macOS, 3 = Ubu2604 (Linux), 4 = Raspbian (Raspberry Pi OS), 5 = Jetson (NVIDIA).
# ITOM_PLUGIN_PLATFORM = Auto detects the platform; set it explicitly e.g. when building in a
# container or cross-compiling for a Raspberry Pi or a Jetson.
set(ITOM_PLUGIN_PLATFORM "Auto" CACHE STRING
    "Column of the plugin tables (plugins_options.cmake): Auto, Windows, macOS, Linux, Raspbian or Jetson")
set_property(CACHE ITOM_PLUGIN_PLATFORM PROPERTY STRINGS Auto Windows macOS Linux Raspbian Jetson)

set(_itom_plugin_platform "${ITOM_PLUGIN_PLATFORM}")
if(_itom_plugin_platform STREQUAL "Auto")
    set(_itom_plugin_platform "Linux")
    if(WIN32)
        set(_itom_plugin_platform "Windows")
    elseif(APPLE)
        set(_itom_plugin_platform "macOS")
    elseif(EXISTS "/etc/nv_tegra_release")
        # NVIDIA Linux for Tegra (JetPack)
        set(_itom_plugin_platform "Jetson")
    elseif(EXISTS "/etc/rpi-issue")
        # Raspberry Pi OS
        set(_itom_plugin_platform "Raspbian")
    elseif(EXISTS "/proc/device-tree/model")
        file(STRINGS "/proc/device-tree/model" _itom_plugin_model)
        if(_itom_plugin_model MATCHES "Raspberry Pi")
            set(_itom_plugin_platform "Raspbian")
        elseif(_itom_plugin_model MATCHES "Jetson")
            set(_itom_plugin_platform "Jetson")
        endif()
    endif()
endif()

if(_itom_plugin_platform STREQUAL "Windows")
    set(ITOM_PLUGIN_TABLE_COLUMN 1)
elseif(_itom_plugin_platform STREQUAL "macOS")
    set(ITOM_PLUGIN_TABLE_COLUMN 2)
elseif(_itom_plugin_platform STREQUAL "Linux")
    set(ITOM_PLUGIN_TABLE_COLUMN 3)
elseif(_itom_plugin_platform STREQUAL "Raspbian")
    set(ITOM_PLUGIN_TABLE_COLUMN 4)
elseif(_itom_plugin_platform STREQUAL "Jetson")
    set(ITOM_PLUGIN_TABLE_COLUMN 5)
else()
    message(FATAL_ERROR "Invalid ITOM_PLUGIN_PLATFORM '${ITOM_PLUGIN_PLATFORM}' "
        "(Auto, Windows, macOS, Linux, Raspbian or Jetson)")
endif()
message(STATUS "Plugin build options of ${PROJECT_NAME}: column '${_itom_plugin_platform}'")

# Description of the letters in the plugin table below (one letter per plugin and platform):
#
# X (Off):     The plugin is currently not supported on this platform, either because required
#              resources are not available or because it has not been tested and approved yet.
# D (Default): Tested and approved. The plugin can be built without additional 3rd party
#              resources or with those provided via itomProject/external. Default plugins are
#              part of the installer and shipped with every itom distribution.
# S (Setup):   Tested and approved, but the plugin needs additional resources that are not
#              provided by the itom project, usually because of conflicting licenses. Setup
#              plugins are part of the installer and shipped. Their usage usually requires
#              additional resources, as described in the respective plugin documentation.
# T (Test):    The plugin is currently in the process of being tested and approved. It is not
#              yet part of the installer and the shipment process.
#
# The CMake option PLUGIN_BUILD_OPTION selects which plugins are enabled:
# default = D, setup = D and S, test = D, S and T.
macro(itom_plugin_option PLUGIN_ID)

    set(PLUGINS_LIST    # Legend: X = OFF, D = Default, S = Setup, T = Test
    "+---------------------------------+---------------------------------------------+"
    "| **Plugin**                      |  Win  | macOS | Ubu2604 | Raspbian | Jetson |"
    "+=================================+=============================================+"
    "| PLUGIN_evaluateGeometrics       |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_itom1DQwtPlot            |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_itom2DQwtPlot            |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_itomIsoGLFigurePlugin    |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_matplotlibPlot           |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_motorController          |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_plotlyPlot               |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_slider2D                 |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_twipOGLPlugin            |   D   |   D   |    D    |    D     |   D    |"
    "+---------------------------------+---------------------------------------------+"
    "| PLUGIN_vtk3dVisualizer          |   D   |   D   |    D    |    D     |   D    |"
    )

    set(PATTERN "${PLUGIN_ID}.*$")

    # column of the table (see ITOM_PLUGIN_PLATFORM above)
    set(INDEX ${ITOM_PLUGIN_TABLE_COLUMN})

    foreach(PLUGIN_ROW ${PLUGINS_LIST})
        # get row
        string(REGEX MATCH ${PATTERN} MATCHSTRING ${PLUGIN_ROW})
        if(MATCHSTRING)

            string(REPLACE "|" ";" SPLIT_LIST "${MATCHSTRING}")
            list(GET SPLIT_LIST ${INDEX} ELEMENT)
            string(STRIP "${ELEMENT}" VALUE)

            # case DEFAULT
            if(PLUGIN_BUILD_OPTION STREQUAL "default" AND VALUE STREQUAL "D")
                option(${PLUGIN_ID} "Build with this plugin." ON)
            # case SETUP
            elseif(PLUGIN_BUILD_OPTION STREQUAL "setup" AND (VALUE STREQUAL "D" OR VALUE STREQUAL "S"))
                option(${PLUGIN_ID} "Build with this plugin." ON)
                SET(${PLUGIN_ID} ON CACHE BOOL "Build with this plugin." FORCE)
            # case TEST
            elseif(PLUGIN_BUILD_OPTION STREQUAL "test" AND (VALUE STREQUAL "D" OR VALUE STREQUAL "S" OR VALUE STREQUAL "T"))
                option(${PLUGIN_ID} "Build with this plugin." ON)
                SET(${PLUGIN_ID} ON CACHE BOOL "Build with this plugin." FORCE)
            else()
                option(${PLUGIN_ID} "Build with this plugin." OFF)
            endif()
        endif(MATCHSTRING)
    endforeach()
endmacro()
