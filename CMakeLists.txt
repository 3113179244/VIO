cmake_minimum_required(VERSION 3.16)

project(VIO LANGUAGES CXX)

# ==================================================
# Build Options（构建选项）
# ==================================================

option(ENABLE_QT_GUI
       "Enable Qt GUI (integrated as vio_viewer target from QT/)"
       ON)


# ==================================================
# Default Build Type & Compile Commands
# ==================================================

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
        "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()


# ==================================================
# Output Directories
# ==================================================

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")


# ==================================================
# Extra Dependencies
# ==================================================

set(VIO_EXTRA_INCLUDE_DIRS "")
set(VIO_EXTRA_LIBS "")
set(VIO_COMPILE_DEFS "")
set(VIO_RPATH_DIRS "")


# ==================================================
# OpenCV / Eigen / Ceres / Threads
# ==================================================

find_package(OpenCV REQUIRED COMPONENTS
    core
    imgproc
    imgcodecs
    features2d
    calib3d
)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Ceres REQUIRED)
find_package(Threads REQUIRED)


# ==================================================
# Sophus（优先系统包，失败回退到 Thirdparty/Sophus）
# ==================================================

find_package(Sophus CONFIG QUIET)

if(TARGET Sophus::Sophus)
    set(SOPHUS_STATUS "System (Sophus::Sophus)")
    list(APPEND VIO_EXTRA_LIBS Sophus::Sophus)
elseif(TARGET Sophus)
    set(SOPHUS_STATUS "System (Sophus)")
    list(APPEND VIO_EXTRA_LIBS Sophus)
elseif(Sophus_FOUND AND Sophus_INCLUDE_DIRS)
    set(SOPHUS_STATUS "System (${Sophus_INCLUDE_DIRS})")
    list(APPEND VIO_EXTRA_INCLUDE_DIRS ${Sophus_INCLUDE_DIRS})
elseif(EXISTS "${PROJECT_SOURCE_DIR}/Thirdparty/Sophus/sophus/se3.hpp")
    set(SOPHUS_STATUS "Thirdparty/Sophus")
    list(APPEND VIO_EXTRA_INCLUDE_DIRS "${PROJECT_SOURCE_DIR}/Thirdparty/Sophus")

    find_package(fmt QUIET)
    if(TARGET fmt::fmt)
        list(APPEND VIO_EXTRA_LIBS fmt::fmt)
    else()
        list(APPEND VIO_COMPILE_DEFS SOPHUS_USE_BASIC_LOGGING=1)
    endif()
else()
    message(FATAL_ERROR "[ERROR][CMake] Sophus not found!")
endif()


# ==================================================
# DBoW3（位置识别 / 重定位 / 回环检测）
# ==================================================

find_package(DBoW3 QUIET CONFIG)

if(TARGET DBoW3::DBoW3)
    list(APPEND VIO_EXTRA_LIBS DBoW3::DBoW3)
elseif(TARGET DBoW3)
    list(APPEND VIO_EXTRA_LIBS DBoW3)
elseif(DBoW3_FOUND AND DBoW3_LIBRARIES)
    list(APPEND VIO_EXTRA_INCLUDE_DIRS ${DBoW3_INCLUDE_DIRS})
    list(APPEND VIO_EXTRA_LIBS ${DBoW3_LIBRARIES})

    foreach(_lib IN LISTS DBoW3_LIBRARIES)
        if(IS_ABSOLUTE "${_lib}" AND EXISTS "${_lib}")
            get_filename_component(_lib_dir "${_lib}" DIRECTORY)
            list(APPEND VIO_RPATH_DIRS "${_lib_dir}")
        endif()
    endforeach()
else()
    set(DBOW3_LOCAL_ROOT "${PROJECT_SOURCE_DIR}/Thirdparty/DBoW3")

    set(_DBOW3_LIB_HINTS
        "${DBOW3_LOCAL_ROOT}/install/lib"
        "${DBOW3_LOCAL_ROOT}/build/src"
        "${DBOW3_LOCAL_ROOT}/lib"
        /usr/local/lib
        /usr/lib
    )
    if(CMAKE_LIBRARY_ARCHITECTURE)
        list(APPEND _DBOW3_LIB_HINTS "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}")
    endif()

    find_path(DBOW3_INCLUDE_DIR
        NAMES DBoW3/DBoW3.h
        HINTS
            "${DBOW3_LOCAL_ROOT}/install"
            /usr/local
            /usr
        PATH_SUFFIXES include
    )

    find_library(DBOW3_LIBRARY
        NAMES DBoW3
        HINTS ${_DBOW3_LIB_HINTS}
    )

    if(DBOW3_INCLUDE_DIR AND DBOW3_LIBRARY)
        list(APPEND VIO_EXTRA_INCLUDE_DIRS "${DBOW3_INCLUDE_DIR}")
        list(APPEND VIO_EXTRA_LIBS "${DBOW3_LIBRARY}")

        get_filename_component(DBOW3_LIB_DIR "${DBOW3_LIBRARY}" DIRECTORY)
        list(APPEND VIO_RPATH_DIRS "${DBOW3_LIB_DIR}")
    else()
        message(FATAL_ERROR
            "[ERROR][CMake] DBoW3 not found! "
            "Please install DBoW3 or place it under Thirdparty/DBoW3.")
    endif()
endif()


# ==================================================
# VIO Core Sources（仅收录已实现源文件，占位模块实现后取消注释）
# ==================================================

set(VIO_CORE_SOURCES
    # System / Settings
    src/System.cc
    src/Settings.cc

    # Camera Models
    src/CameraModels/Pinhole.cc
    src/CameraModels/KannalaBrandt8.cc

    # 待实现占位模块（实现时取消注释，并建议统一 ImuFactor 与 ImuTypes 大小写）
    # src/Map.cc
    # src/MapPoint.cc
    # src/KeyFrame.cc
    # src/KeyFrameDatabase.cc
    # src/Frame.cc
    # src/Converter.cc
    # src/GeometricTools.cc
    # src/TwoViewReconstruction.cc
    # src/ORBextractor.cc
    # src/ORBmatcher.cc
    # src/Tracking.cc
    # src/LocalMapping.cc
    # src/LoopClosing.cc
    # src/Optimizer.cc
    # src/MLPnPsolver.cc
    # src/Sim3Solver.cc
    # src/ImuTypes.cc
    # src/IMUFactor.cc
    # src/FrameDrawer.cc
)

foreach(_source IN LISTS VIO_CORE_SOURCES)
    if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${_source}")
        message(FATAL_ERROR "[ERROR][CMake] Source file does not exist: ${_source}")
    endif()
endforeach()


# ==================================================
# VIO Core Library Target
# ==================================================

add_library(vio_core
    ${VIO_CORE_SOURCES}
)

target_compile_features(vio_core PUBLIC cxx_std_17)

set_target_properties(vio_core PROPERTIES
    CXX_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
)

target_include_directories(vio_core
    PUBLIC
        "${PROJECT_SOURCE_DIR}/include"
)

target_include_directories(vio_core
    SYSTEM PUBLIC
        ${OpenCV_INCLUDE_DIRS}
        ${VIO_EXTRA_INCLUDE_DIRS}
)

target_link_libraries(vio_core
    PUBLIC
        ${OpenCV_LIBS}
        Eigen3::Eigen
        Ceres::ceres
        Threads::Threads
        ${VIO_EXTRA_LIBS}
)

if(VIO_COMPILE_DEFS)
    target_compile_definitions(vio_core PUBLIC ${VIO_COMPILE_DEFS})
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(vio_core
        PRIVATE
            -Wall
            -Wextra
            -Wpedantic
    )
endif()


# ==================================================
# Qt GUI Target（独立静态库 vio_viewer，不污染 vio_core）
# ==================================================

set(QT_GUI_STATUS "Disabled (Headless)")

if(ENABLE_QT_GUI)
    find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets)
    find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets)

    if(QT_VERSION_MAJOR EQUAL 6)
        find_package(Qt6 REQUIRED COMPONENTS OpenGL OpenGLWidgets)
        set(VIO_QT_LIBS
            Qt6::Widgets
            Qt6::OpenGL
            Qt6::OpenGLWidgets
        )
    else()
        set(VIO_QT_LIBS Qt5::Widgets)
    endif()

    find_package(OpenGL REQUIRED)

    set(VIO_GUI_DIR "${PROJECT_SOURCE_DIR}/QT")

    set(VIO_GUI_SOURCES
        "${VIO_GUI_DIR}/Viewer.h"
        "${VIO_GUI_DIR}/Viewer.cc"
        "${VIO_GUI_DIR}/MapDrawer.h"
        "${VIO_GUI_DIR}/MapDrawer.cc"
        "${VIO_GUI_DIR}/ImageViewer.h"
        "${VIO_GUI_DIR}/ImageViewer.cc"
        "${VIO_GUI_DIR}/ViewerAdapter.h"
        "${VIO_GUI_DIR}/ViewerAdapter.cc"
        "${VIO_GUI_DIR}/ViewerData.h"
    )

    foreach(_source IN LISTS VIO_GUI_SOURCES)
        if(NOT EXISTS "${_source}")
            message(FATAL_ERROR
                "[ERROR][CMake] Qt GUI source file does not exist: ${_source}\n"
                "Check the QT/ directory or configure with -DENABLE_QT_GUI=OFF.")
        endif()
    endforeach()

    add_library(vio_viewer STATIC
        ${VIO_GUI_SOURCES}
    )

    target_compile_features(vio_viewer PUBLIC cxx_std_17)

    set_target_properties(vio_viewer PROPERTIES
        AUTOMOC ON
        CXX_EXTENSIONS OFF
        POSITION_INDEPENDENT_CODE ON
    )

    target_include_directories(vio_viewer
        PUBLIC
            "${VIO_GUI_DIR}"
    )

    target_include_directories(vio_viewer
        SYSTEM PUBLIC
            ${OpenCV_INCLUDE_DIRS}
    )

    target_link_libraries(vio_viewer
        PUBLIC
            ${VIO_QT_LIBS}
            OpenGL::GL
            Eigen3::Eigen
            ${OpenCV_LIBS}
    )

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        # 不强加 -Wpedantic，避免部分 Qt 头文件产生额外警告
        target_compile_options(vio_viewer
            PRIVATE
                -Wall
                -Wextra
        )
    endif()

    set(QT_GUI_STATUS "Enabled (Qt${QT_VERSION_MAJOR}, target vio_viewer)")
endif()


# ==================================================
# Main Executable Target
# ==================================================

add_executable(VIO
    src/main.cc
)

target_compile_features(VIO PRIVATE cxx_std_17)
set_target_properties(VIO PROPERTIES CXX_EXTENSIONS OFF)

target_link_libraries(VIO
    PRIVATE
        vio_core
)

if(ENABLE_QT_GUI)
    target_link_libraries(VIO PRIVATE vio_viewer)
    target_compile_definitions(VIO PRIVATE USE_QT_GUI)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(VIO
        PRIVATE
            -Wall
            -Wextra
    )
endif()


# ==================================================
# Runtime Library Path（构建期与安装期 RPATH）
# ==================================================

if(VIO_RPATH_DIRS)
    list(REMOVE_DUPLICATES VIO_RPATH_DIRS)
endif()

set(VIO_BIN_RPATH "$ORIGIN/../lib" ${VIO_RPATH_DIRS})

get_target_property(_vio_core_type vio_core TYPE)
if(_vio_core_type STREQUAL "SHARED_LIBRARY")
    set_target_properties(vio_core PROPERTIES
        BUILD_RPATH "${VIO_RPATH_DIRS}"
        INSTALL_RPATH "$ORIGIN"
    )
endif()

set_target_properties(VIO PROPERTIES
    BUILD_RPATH "${VIO_BIN_RPATH}"
    INSTALL_RPATH "$ORIGIN/../lib"
)


# ==================================================
# Install Rules
# ==================================================

include(GNUInstallDirs)

install(TARGETS VIO
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
)

install(TARGETS vio_core
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)


# ==================================================
# Status Summary
# ==================================================

message(STATUS "======================================")
message(STATUS "             VIO Configuration")
message(STATUS "======================================")
message(STATUS "OpenCV:    ${OpenCV_VERSION}")
message(STATUS "Eigen:     ${Eigen3_VERSION}")
message(STATUS "Ceres:     ${Ceres_VERSION}")
message(STATUS "Sophus:    ${SOPHUS_STATUS}")
message(STATUS "DBoW3:     Enabled")
message(STATUS "Qt GUI:    ${QT_GUI_STATUS}")
message(STATUS "C++:       17 (target_compile_features)")
message(STATUS "Build:     ${CMAKE_BUILD_TYPE}")
message(STATUS "Output:    ${CMAKE_BINARY_DIR}")
message(STATUS "Backend:   Ceres (no g2o)")
message(STATUS "Frontend:  ORB-SLAM3 Style (no Pangolin)")
message(STATUS "======================================")