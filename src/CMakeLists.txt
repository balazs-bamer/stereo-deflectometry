cmake_minimum_required(VERSION 3.21) # find_path(... NO_CACHE)

project(deflectometryGui LANGUAGES C CXX)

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
# imgproc and objdetect draw the display's aiming pattern, its text and ArUco markers. The marker API of
# objdetect needs OpenCV 4.7.
find_package(OpenCV 4.7 REQUIRED COMPONENTS core imgproc objdetect)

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
        -DENABLE_ITOM_EXTERNAL:BOOL=OFF
        -DBUILD_ITOM_EXTERNAL:BOOL=OFF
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


# The other submodules, next to itomProject in the repository root.
set(SUBMODULE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")
foreach(submodule IN ITEMS yaml-cpp cpp-logger gismo)
    if(NOT EXISTS "${SUBMODULE_ROOT}/${submodule}/CMakeLists.txt")
        message(FATAL_ERROR "${submodule} sources not found in ${SUBMODULE_ROOT}/${submodule}. "
                            "Run: git submodule update --init --recursive ${submodule}")
    endif()
endforeach()
if(NOT EXISTS "${SUBMODULE_ROOT}/cpp-logger/cpp-memory-manager/PoolAllocator.h") # included by Log.h
    message(FATAL_ERROR "cpp-logger's own submodule cpp-memory-manager is missing. "
                        "Run: git submodule update --init --recursive cpp-logger")
endif()

# The calibration code is in the private submodule calibration-s-d, which has no CMakeLists.txt.
# With DEFLECTOMETRY_USE_CALIBRATION its sources are compiled into deflectometryCore, together with
# goptical, its own submodule, and USE_CALIBRATION is defined for all code using deflectometryCore.
# Off by default if calibration-s-d is not checked out, as in a clone of the public repository only.
set(CALIBRATION_ROOT "${SUBMODULE_ROOT}/calibration-s-d")
set(CALIBRATION_SOURCE_DIR "${CALIBRATION_ROOT}/src")
set(GOPTICAL_SOURCE_DIR "${CALIBRATION_ROOT}/goptical")
if(EXISTS "${CALIBRATION_SOURCE_DIR}/CameraFit.h")
    set(CALIBRATION_DEFAULT ON)
else()
    set(CALIBRATION_DEFAULT OFF)
endif()
option(DEFLECTOMETRY_USE_CALIBRATION "Compile the calibration code in the private submodule calibration-s-d"
       ${CALIBRATION_DEFAULT})
if(DEFLECTOMETRY_USE_CALIBRATION)
    if(NOT EXISTS "${CALIBRATION_SOURCE_DIR}/CameraFit.h")
        message(FATAL_ERROR "calibration-s-d sources not found in ${CALIBRATION_SOURCE_DIR}. Run: "
                            "git submodule update --init --recursive calibration-s-d, "
                            "or configure with -DDEFLECTOMETRY_USE_CALIBRATION=OFF")
    endif()
    if(NOT EXISTS "${GOPTICAL_SOURCE_DIR}/CMakeLists.txt")
        message(FATAL_ERROR "goptical sources not found in ${GOPTICAL_SOURCE_DIR}. "
                            "Run: git submodule update --init --recursive calibration-s-d")
    endif()
    message(STATUS "Calibration: on (${CALIBRATION_ROOT})")
else()
    message(STATUS "Calibration: off")
endif()

# A sanitizer for GCC or Clang, as -fsanitize= takes it: thread, or address,undefined for example. Empty: none.
# It instruments every target from here on, the submodules included, and G+Smo, whose spline code runs inside the
# parallel loops. itom, Qt, OpenCV and GoogleTest stay uninstrumented, so a sanitized GUI reports false races: use it
# for the tests and the CLI. Use a build directory of its own, as the instrumented code runs several times slower.
set(DEFLECTOMETRY_SANITIZER "" CACHE STRING "Sanitizer to build with, e.g. thread or address,undefined; empty for none")
set(GISMO_SANITIZER_ARGS "")
if(DEFLECTOMETRY_SANITIZER)
    set(SANITIZER_FLAGS "-fsanitize=${DEFLECTOMETRY_SANITIZER}" -fno-omit-frame-pointer)
    add_compile_options(${SANITIZER_FLAGS})
    add_link_options("-fsanitize=${DEFLECTOMETRY_SANITIZER}")
    # G+Smo links its library with -z defs, so the sanitizer's runtime must be linked there too.
    list(JOIN SANITIZER_FLAGS " " SANITIZER_FLAGS_STRING)
    set(GISMO_SANITIZER_ARGS
        "-DCMAKE_CXX_FLAGS:STRING=${SANITIZER_FLAGS_STRING}"
        "-DCMAKE_SHARED_LINKER_FLAGS:STRING=-fsanitize=${DEFLECTOMETRY_SANITIZER}")
    message(STATUS "Sanitizer: ${DEFLECTOMETRY_SANITIZER}")
endif()

# yaml-cpp: static library. Its tests and install rules are off anyway when it is not the top-level
# project. It requires CMake 3.15, so option() takes these plain variables.
set(YAML_CPP_BUILD_TOOLS OFF)
set(YAML_CPP_BUILD_CONTRIB OFF)
set(YAML_BUILD_SHARED_LIBS OFF)
add_subdirectory("${SUBMODULE_ROOT}/yaml-cpp" yaml-cpp EXCLUDE_FROM_ALL) # target yaml-cpp::yaml-cpp

# cpp-logger: header-only. Its demos, tests and benchmarks are off when it is not the top-level
# project. Its std app interface needs threads, its QueueStdBoost would also need the Boost headers.
add_subdirectory("${SUBMODULE_ROOT}/cpp-logger" cpp-logger EXCLUDE_FROM_ALL) # target cpp-logger::cpp-logger
find_package(Threads REQUIRED)

# goptical (GPLv3), only with the calibration: it defines a shared and a static library and adds its
# tools, examples and tests unconditionally. EXCLUDE_FROM_ALL builds only what we link, the static
# library. Its include directory is set with include_directories() for its own tree only, so it is
# added here.
if(DEFLECTOMETRY_USE_CALIBRATION)
    set(CMAKE_MESSAGE_LOG_LEVEL NOTICE) # goptical prints its whole source list as one status message
    add_subdirectory("${GOPTICAL_SOURCE_DIR}" goptical EXCLUDE_FROM_ALL)
    unset(CMAKE_MESSAGE_LOG_LEVEL)
    target_include_directories(goptical_static SYSTEM INTERFACE "${GOPTICAL_SOURCE_DIR}/include")
endif()

# G+Smo is a separate CMake project in <build>/gismo, like itom: it forces cache variables such as
# CMAKE_CONFIGURATION_TYPES and CMAKE_BUILD_TYPE and assumes it is the top-level project. Only the
# shared library is built, without examples.
# G+Smo uses our Eigen 5 (GISMO_Eigen=Find with Eigen_DIR). Without these, it would clone Eigen 5.0.0
# from GitHub into the submodule and build the library against a different Eigen than our code.
# G+Smo includes Eigen into namespace gsEigen, so our code reaches Eigen only through LinearAlgebra.h,
# which makes Eigen an alias of gsEigen.
set(GISMO_SOURCE_DIR "${SUBMODULE_ROOT}/gismo")
set(GISMO_BUILD_DIR "${CMAKE_BINARY_DIR}/gismo")
set(GISMO_LIBRARY_FILE "${GISMO_BUILD_DIR}/lib/${CMAKE_SHARED_LIBRARY_PREFIX}gismo${CMAKE_SHARED_LIBRARY_SUFFIX}")
ExternalProject_Add(gismoProject
    SOURCE_DIR       "${GISMO_SOURCE_DIR}"
    BINARY_DIR       "${GISMO_BUILD_DIR}"
    CMAKE_ARGS
        "-DCMAKE_BUILD_TYPE:STRING=${CMAKE_BUILD_TYPE}"
        "-DCMAKE_C_COMPILER:FILEPATH=${CMAKE_C_COMPILER}"
        "-DCMAKE_CXX_COMPILER:FILEPATH=${CMAKE_CXX_COMPILER}"
        -DGISMO_BUILD_LIB:BOOL=ON
        -DGISMO_BUILD_EXAMPLES:BOOL=OFF
        -DGISMO_BUILD_UNITTESTS:BOOL=OFF
        -DGISMO_Eigen:STRING=Find
        "-DEigen_DIR:PATH=${EIGEN5_INCLUDE_DIR}"
        ${GISMO_SANITIZER_ARGS}  # nothing without DEFLECTOMETRY_SANITIZER, so other builds keep their G+Smo
    BUILD_COMMAND   "${CMAKE_COMMAND}" --build <BINARY_DIR> --target gismo # not gismo_static
    CONFIGURE_HANDLED_BY_BUILD ON
    BUILD_ALWAYS     ON
    INSTALL_COMMAND  ""
    BUILD_BYPRODUCTS "${GISMO_LIBRARY_FILE}"
)
# The build directory holds the generated gsCore/gsConfig.h. An imported target's include
# directories must exist when CMake generates, before G+Smo is configured.
file(MAKE_DIRECTORY "${GISMO_BUILD_DIR}")
add_library(gismo::gismo SHARED IMPORTED)
set_target_properties(gismo::gismo PROPERTIES
    IMPORTED_LOCATION "${GISMO_LIBRARY_FILE}"
    INTERFACE_INCLUDE_DIRECTORIES
        "${GISMO_SOURCE_DIR}/src;${GISMO_SOURCE_DIR}/external;${GISMO_SOURCE_DIR}/optional;${GISMO_BUILD_DIR}"
    INTERFACE_LINK_LIBRARIES Eigen3::Eigen) # G+Smo's headers include <Eigen/...>
add_dependencies(gismo::gismo gismoProject)


# Code without itom and Qt, shared by the application and the unit tests. The helpers are in util/, included as
# "util/<header>" from outside it.
add_library(deflectometryCore STATIC
    Device.h
    Device.cpp
    Camera.h
    Camera.cpp
    CameraReal.h
    CameraSimulated.h
    CameraSimulated.cpp
    Deflectometry.h
    Deflectometry.cpp
    Display.h
    Display.cpp
    DisplayReal.h
    DisplayReal.cpp
    DisplaySimulated.h
    DisplaySimulated.cpp
    Mirror.h
    Mirror.cpp
    MirrorThbs.h
    MirrorThbs.cpp
    PhaseMeasure.h
    PhaseMeasure3.h
    Types.h
    util/aimingPattern.h
    util/aimingPattern.cpp
    util/aimingOverlay.h
    util/aimingOverlay.cpp
    util/CoordinateTransform.h
    util/CoordinateTransform.cpp
    util/LinearAlgebra.h
    util/mathUtil.cpp
    util/mathUtil.h
    util/NeumaierSum.h
    util/Progress.h
    util/Progress.cpp
    util/ThreadPool.h
    util/ThreadPool.cpp
    util/Timestamp.h
    util/Timestamp.cpp
    util/yamlHelpers.cpp
    util/yamlHelpers.h
    util/log.h
    util/log.cpp
)
target_include_directories(deflectometryCore PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
# Camera.h includes <opencv2/core/mat.hpp>. OpenCV's imported targets carry no include directories
# (on Debian/Ubuntu the headers are in /usr/include/opencv4), so they are added explicitly.
target_include_directories(deflectometryCore SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(deflectometryCore PUBLIC
    Eigen3::Eigen
    gismo::gismo # LinearAlgebra.h, included by every header using Eigen, includes G+Smo
    yaml-cpp::yaml-cpp # yamlHelpers.h, included by mathUtil.h, includes <yaml-cpp/yaml.h>
    # util/log.h includes cpp-logger's headers: the target gives cpp-logger/src and, for Log.h's PoolAllocator.h,
    # cpp-logger/cpp-memory-manager. Its std app interface needs threads.
    cpp-logger::cpp-logger
    Threads::Threads
    ${OpenCV_LIBS}
)
# USE_CALIBRATION is PUBLIC: headers may test it, so every translation unit must see the same value.
if(DEFLECTOMETRY_USE_CALIBRATION)
    target_sources(deflectometryCore PRIVATE
        "${CALIBRATION_SOURCE_DIR}/CameraFit.h"
        "${CALIBRATION_SOURCE_DIR}/CameraFit.cpp"
        "${CALIBRATION_SOURCE_DIR}/DisplayFit.h"
        "${CALIBRATION_SOURCE_DIR}/DisplayFit.cpp"
        "${CALIBRATION_SOURCE_DIR}/MirrorZernike.h"
        "${CALIBRATION_SOURCE_DIR}/MirrorZernike.cpp"
        "${CALIBRATION_SOURCE_DIR}/PhaseMeasure7.h"
        "${CALIBRATION_SOURCE_DIR}/PhaseMeasureDual.h"
        "${CALIBRATION_SOURCE_DIR}/PhaseMeasureDual.cpp"
        "${CALIBRATION_SOURCE_DIR}/Zernike.h"
        "${CALIBRATION_SOURCE_DIR}/Zernike.cpp"
    )
    target_include_directories(deflectometryCore PUBLIC "${CALIBRATION_SOURCE_DIR}")
    target_compile_definitions(deflectometryCore PUBLIC USE_CALIBRATION)
    target_link_libraries(deflectometryCore PUBLIC goptical_static)
endif()

# The Qt main window and its windows and dialogs, in gui/.
add_executable(deflectometryGui
    deflectometryGui.cpp
    gui/aboutDialog.h
    gui/aboutDialog.cpp
    gui/AimDialog.h
    gui/AimDialog.cpp
    gui/Capture.h
    gui/Capture.cpp
    gui/configurationFile.h
    gui/configurationFile.cpp
    gui/DisplayWindow.h
    gui/DisplayWindow.cpp
    gui/exceptionText.h
    gui/exceptionText.cpp
    gui/imageConversion.h
    gui/imageConversion.cpp
    gui/ImageView.h
    gui/ImageView.cpp
    gui/itomPlugin.h
    gui/itomPlugin.cpp
    gui/ParameterForm.h
    gui/ParameterForm.cpp
    gui/Runner.h
    gui/Runner.cpp
    gui/TryVideoDialog.h
    gui/TryVideoDialog.cpp
)
add_dependencies(deflectometryGui itomProject)

# The window icon in the sizes window managers ask for, rendered from gui/icons/logo.svg and logo-small.svg, see
# gui/icons/makeLogo.py. Compiled in, as :/icons/logo-<size>.png.
qt_add_resources(deflectometryGui icons
    PREFIX "/icons"
    BASE gui/icons
    FILES
        gui/icons/logo-16.png
        gui/icons/logo-24.png
        gui/icons/logo-32.png
        gui/icons/logo-48.png
        gui/icons/logo-64.png
        gui/icons/logo-128.png
        gui/icons/logo-256.png
)

target_include_directories(deflectometryGui PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${ITOM_SOURCE_DIR}/itom" # itom headers are used from the source tree, e.g. "common/addInInterface.h"
)

target_compile_definitions(deflectometryGui PRIVATE
    DEFLECTOMETRY_ITOM_PLUGIN_DIR="${ITOM_APP_DIR}/plugins"
    DEFLECTOMETRY_ITOM_DESIGNER_DIR="${ITOM_APP_DIR}/designer"
)

target_link_libraries(deflectometryGui PRIVATE
    deflectometryCore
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
    gismo::gismo
    yaml-cpp::yaml-cpp
    cpp-logger::cpp-logger
    Threads::Threads
)

# The same experiment on the command line, without Qt and itom, for scripts and batch runs.
add_executable(deflectometryCli
    deflectometryCli.cpp
)
target_link_libraries(deflectometryCli PRIVATE
    deflectometryCore
)


# Unit tests in ../test and, with the calibration, in calibration-s-d/test. Run them with ctest from the
# build directory. They need G+Smo (through deflectometryCore) but not itom, so
# cmake --build <build> --target <test> builds G+Smo and them only.
# Same scheme as V4L2: off without GoogleTest.
option(DEFLECTOMETRY_BUILD_TESTS "Build the unit tests in ../test and calibration-s-d/test, needs GoogleTest" ON)
if(DEFLECTOMETRY_BUILD_TESTS)
    find_package(GTest)
    if(GTest_FOUND)
        message(STATUS "Unit tests: on")
        enable_testing()
        add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../test" test)
        if(DEFLECTOMETRY_USE_CALIBRATION)
            add_subdirectory("${CALIBRATION_ROOT}/test" calibration-test)
        endif()
    else()
        message(STATUS "Unit tests: off (GoogleTest not found, install libgtest-dev)")
    endif()
endif()
