cmake_minimum_required(VERSION 3.21) # find_path(... NO_CACHE)

project(deflectometry LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23) # only for our code, itom keeps its own C++17
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# itom is built with the same build type, so the imported library names below match.
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type of this project and of itom" FORCE)
endif()

set(ITOM_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../itomProject" CACHE PATH "itomProject source tree")
set(ITOM_CMAKE_ARGS "" CACHE STRING
    "Additional arguments for configuring itom, separated by ';', e.g. -DPLUGIN_GLDisplay=ON")

if(NOT EXISTS "${ITOM_SOURCE_DIR}/itom/CMakeLists.txt")
    message(FATAL_ERROR "itom sources not found in ${ITOM_SOURCE_DIR}. "
                        "Run: git submodule update --init --recursive itomProject")
endif()

# itom gets the same Qt and OpenCV, so its libraries and plugins are ABI compatible with ours.
find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets UiPlugin) # UiPlugin: interface of the plot plugins
find_package(OpenCV REQUIRED COMPONENTS core)

# Eigen 5, header-only. EIGEN5_ROOT is an install prefix or an unpacked source tree, both work.
# If it is empty, the default locations and CMAKE_PREFIX_PATH are searched.
set(EIGEN5_ROOT "" CACHE PATH "Eigen 5 install prefix or source tree")
if(EIGEN5_ROOT)
    set(EIGEN5_SEARCH HINTS "${EIGEN5_ROOT}" NO_DEFAULT_PATH) # do not fall back to another Eigen
endif()
# Eigen/Version exists since Eigen 5, so older installations are not found at all.
find_path(EIGEN5_INCLUDE_DIR NAMES Eigen/Version PATH_SUFFIXES include/eigen3 eigen3 ${EIGEN5_SEARCH}
          NO_CACHE) # searched again on every configure, so a changed EIGEN5_ROOT takes effect
if(NOT EIGEN5_INCLUDE_DIR)
    message(FATAL_ERROR "Eigen 5 not found. Set EIGEN5_ROOT to its install prefix or source tree.")
endif()

file(READ "${EIGEN5_INCLUDE_DIR}/Eigen/Version" EIGEN5_VERSION_HEADER)
foreach(part MAJOR MINOR PATCH)
    string(REGEX MATCH "define[ \t]+EIGEN_${part}_VERSION[ \t]+([0-9]+)" EIGEN5_MATCH "${EIGEN5_VERSION_HEADER}")
    set(EIGEN5_${part}_VERSION "${CMAKE_MATCH_1}")
endforeach()
set(EIGEN5_VERSION "${EIGEN5_MAJOR_VERSION}.${EIGEN5_MINOR_VERSION}.${EIGEN5_PATCH_VERSION}")
if(NOT EIGEN5_MAJOR_VERSION EQUAL 5)
    message(FATAL_ERROR "Eigen ${EIGEN5_VERSION} found in ${EIGEN5_INCLUDE_DIR}, but Eigen 5 is required.")
endif()
message(STATUS "Eigen ${EIGEN5_VERSION}: ${EIGEN5_INCLUDE_DIR}")

# The same target name as Eigen's own CMake package uses.
add_library(Eigen3::Eigen INTERFACE IMPORTED)
set_target_properties(Eigen3::Eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "${EIGEN5_INCLUDE_DIR}")


# itomProject is configured and built as a separate CMake project in <build>/itom. Its plugins only
# pick up the in-tree itom libraries if the top-level project is itomproject, so add_subdirectory()
# would break them. itom puts its libraries and plugins in <build>/itom/itom.
set(ITOM_BUILD_DIR "${CMAKE_BINARY_DIR}/itom")
set(ITOM_APP_DIR "${ITOM_BUILD_DIR}/itom")

# The V4L2 camera plugin is off by default in itom on Linux. It is switched on when its dependency
# (libv4l-dev on Debian/Ubuntu) is present, and explicitly off otherwise, so that an earlier ON
# does not stick in the itom cache and fail its configure.
find_library(V4LCONVERT_LIBRARY NAMES v4lconvert)
find_path(V4LCONVERT_INCLUDE_DIR NAMES libv4lconvert.h)
if(V4LCONVERT_LIBRARY AND V4LCONVERT_INCLUDE_DIR)
    message(STATUS "itom V4L2 camera plugin: on (${V4LCONVERT_LIBRARY})")
    set(ITOM_V4L2_ARGS -DPLUGIN_V4L2:BOOL=ON "-DV4LCONVERT_LIBRARY:FILEPATH=${V4LCONVERT_LIBRARY}")
else()
    message(STATUS "itom V4L2 camera plugin: off (libv4lconvert not found, install libv4l-dev)")
    set(ITOM_V4L2_ARGS -DPLUGIN_V4L2:BOOL=OFF)
endif()

# The plotly plot needs Qt WebEngine, a large optional dependency. Same scheme as V4L2.
find_package(Qt6 QUIET COMPONENTS WebEngineWidgets)
if(Qt6WebEngineWidgets_FOUND)
    message(STATUS "itom plotlyPlot designer plugin: on")
    set(ITOM_PLOTLY_ARGS -DPLUGIN_plotlyPlot:BOOL=ON)
else()
    message(STATUS "itom plotlyPlot designer plugin: off (Qt6 WebEngineWidgets not found)")
    set(ITOM_PLOTLY_ARGS -DPLUGIN_plotlyPlot:BOOL=OFF)
endif()

set(ITOM_LIBRARIES dataobject itomCommonLib itomCommonQtLib itomCommonPlotLib addinmanager itomFigureOrganizer)
set(ITOM_LIBRARY_FILES "")
foreach(library IN LISTS ITOM_LIBRARIES)
    list(APPEND ITOM_LIBRARY_FILES
         "${ITOM_APP_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}${library}$<$<CONFIG:Debug>:d>${CMAKE_SHARED_LIBRARY_SUFFIX}")
endforeach()

include(ExternalProject)
ExternalProject_Add(itomProject
    SOURCE_DIR       "${ITOM_SOURCE_DIR}"
    BINARY_DIR       "${ITOM_BUILD_DIR}"
    CMAKE_ARGS
        "-DCMAKE_BUILD_TYPE:STRING=${CMAKE_BUILD_TYPE}"
        "-DCMAKE_CXX_COMPILER:FILEPATH=${CMAKE_CXX_COMPILER}"
        "-DQt6_DIR:PATH=${Qt6_DIR}"
        "-DOpenCV_DIR:PATH=${OpenCV_DIR}"
        -DBUILD_QTVERSION:STRING=Qt6
        -DBUILD_WITH_PCL:BOOL=OFF              # no point clouds, saves the PCL and VTK dependency
        -DBUILD_WITH_HELPVIEWER:BOOL=OFF       # qitom help viewer, needs Qt WebEngine
        -DBUILD_ITOM_DESIGNERPLUGINS:BOOL=ON   # plots and widgets, served by ito::StandaloneGraphApi
        -DPLUGIN_itomIsoGLFigurePlugin:BOOL=OFF # uses QGLWidget (qgl.h), which Qt 6 removed
        -DBUILD_UNITTEST:BOOL=OFF
        -DCONSIDER_GIT_SVN:BOOL=OFF            # otherwise qitom regenerates its version header every build
        -DPLUGIN_SerialIO:BOOL=OFF             # includes <qtime>, which only resolves on case-insensitive file systems
        -DPLUGIN_GLDisplay:BOOL=ON             # full-screen pattern displays
        -DPLUGIN_dispWindow:BOOL=ON
        ${ITOM_V4L2_ARGS}
        ${ITOM_PLOTLY_ARGS}
        ${ITOM_CMAKE_ARGS}                     # last, so these override the settings above
    CMAKE_CACHE_ARGS
        "-DCMAKE_PREFIX_PATH:STRING=${CMAKE_PREFIX_PATH}" # a list, which CMAKE_ARGS would split
    CONFIGURE_HANDLED_BY_BUILD ON # itom's build reruns its own configure when its CMake files change
    BUILD_ALWAYS     ON           # let itom's build decide what is out of date
    INSTALL_COMMAND  ""
    BUILD_BYPRODUCTS ${ITOM_LIBRARY_FILES}
)

foreach(library IN LISTS ITOM_LIBRARIES)
    add_library(itom::${library} SHARED IMPORTED)
    set_target_properties(itom::${library} PROPERTIES
        IMPORTED_LOCATION
            "${ITOM_APP_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}${library}${CMAKE_SHARED_LIBRARY_SUFFIX}"
        IMPORTED_LOCATION_DEBUG # itom's CMAKE_DEBUG_POSTFIX
            "${ITOM_APP_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}${library}d${CMAKE_SHARED_LIBRARY_SUFFIX}")
endforeach()


add_executable(deflectometry
    main.cpp
    Camera.h
    Display.h
    Mirror.h
    PhaseMeasure.h
    Ray.h
    ThbFit.h
)
add_dependencies(deflectometry itomProject)

target_include_directories(deflectometry PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${ITOM_SOURCE_DIR}/itom" # itom headers are used from the source tree, e.g. "common/addInInterface.h"
)
target_include_directories(deflectometry SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})

target_compile_definitions(deflectometry PRIVATE
    DEFLECTOMETRY_ITOM_PLUGIN_DIR="${ITOM_APP_DIR}/plugins"
    DEFLECTOMETRY_ITOM_DESIGNER_DIR="${ITOM_APP_DIR}/designer"
)

target_link_libraries(deflectometry PRIVATE
    itom::itomFigureOrganizer
    itom::addinmanager
    itom::itomCommonPlotLib
    itom::itomCommonQtLib
    itom::itomCommonLib
    itom::dataobject
    Qt6::Widgets
    Qt6::UiPlugin
    ${OpenCV_LIBS}
    Eigen3::Eigen
)
