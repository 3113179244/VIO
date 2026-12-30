cmake_minimum_required(VERSION 3.16)

project(VIO LANGUAGES CXX)

# ==================================================
# Build Options
# ==================================================

option(ENABLE_DBOW3
       "Enable DBoW3 place recognition and loop closing"
       ON)

option(ENABLE_MAP_IO
       "Enable Boost serialization and OpenSSL for map I/O"
       ON)


# ==================================================
# C++ Configuration
# ==================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()


# ==================================================
# Output Directories
# ==================================================

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY
    ${PROJECT_SOURCE_DIR}/bin)

set(CMAKE_LIBRARY_OUTPUT_DIRECTORY
    ${PROJECT_SOURCE_DIR}/lib)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY
    ${PROJECT_SOURCE_DIR}/lib)


# ==================================================
# Extra Dependencies
# ==================================================

set(VIO_EXTRA_INCLUDE_DIRS "")
set(VIO_EXTRA_LIBS "")
set(VIO_COMPILE_DEFS "")
set(VIO_RPATH_DIRS "")


# ==================================================
# OpenCV
# ==================================================

find_package(OpenCV REQUIRED COMPONENTS
    core
    imgproc
    imgcodecs
    features2d
    calib3d
    highgui
)


# ==================================================
# Eigen
# ==================================================

find_package(Eigen3 3.3 REQUIRED NO_MODULE)


# ==================================================
# Ceres
# ==================================================

find_package(Ceres REQUIRED)

list(APPEND VIO_COMPILE_DEFS
    USE_CERES
)


# ==================================================
# Threads
# ==================================================

find_package(Threads REQUIRED)


# ==================================================
# Pangolin
# ==================================================

find_package(Pangolin QUIET CONFIG)

if(NOT Pangolin_FOUND)
    find_package(pangolin QUIET CONFIG)
endif()

if(TARGET Pangolin::pangolin)

    set(PANGOLIN_LIBRARIES
        Pangolin::pangolin)

elseif(TARGET pangolin::pangolin)

    set(PANGOLIN_LIBRARIES
        pangolin::pangolin)

elseif(TARGET pangolin)

    set(PANGOLIN_LIBRARIES
        pangolin)

elseif(Pangolin_FOUND AND Pangolin_LIBRARIES)

    set(PANGOLIN_LIBRARIES
        ${Pangolin_LIBRARIES})

else()

    message(FATAL_ERROR
        "Pangolin not found!")

endif()


# ==================================================
# Sophus
# ==================================================

find_package(Sophus CONFIG QUIET)

if(TARGET Sophus::Sophus)

    set(SOPHUS_STATUS
        "System (Sophus::Sophus)")

    list(APPEND VIO_EXTRA_LIBS
        Sophus::Sophus)

elseif(TARGET Sophus)

    set(SOPHUS_STATUS
        "System (Sophus)")

    list(APPEND VIO_EXTRA_LIBS
        Sophus)

elseif(Sophus_FOUND AND Sophus_INCLUDE_DIRS)

    set(SOPHUS_STATUS
        "System (${Sophus_INCLUDE_DIRS})")

    list(APPEND VIO_EXTRA_INCLUDE_DIRS
        ${Sophus_INCLUDE_DIRS})

elseif(EXISTS
    "${PROJECT_SOURCE_DIR}/Thirdparty/Sophus/sophus/se3.hpp")

    set(SOPHUS_STATUS
        "Thirdparty/Sophus")

    list(APPEND VIO_EXTRA_INCLUDE_DIRS
        "${PROJECT_SOURCE_DIR}/Thirdparty/Sophus")

    find_package(fmt QUIET)

    if(TARGET fmt::fmt)

        list(APPEND VIO_EXTRA_LIBS
            fmt::fmt)

    else()

        list(APPEND VIO_COMPILE_DEFS
            SOPHUS_USE_BASIC_LOGGING=1)

    endif()

else()

    message(FATAL_ERROR
        "Sophus not found!")

endif()


# ==================================================
# DBoW3
# Place Recognition / Relocalization / Loop Closing
# ==================================================

set(DBOW3_STATUS "Disabled")

if(ENABLE_DBOW3)

    find_package(DBoW3 QUIET CONFIG)

    if(TARGET DBoW3::DBoW3)

        set(DBOW3_STATUS
            "Config (DBoW3::DBoW3)")

        list(APPEND VIO_EXTRA_LIBS
            DBoW3::DBoW3)

    elseif(TARGET DBoW3)

        set(DBOW3_STATUS
            "Config (DBoW3)")

        list(APPEND VIO_EXTRA_LIBS
            DBoW3)

    elseif(DBoW3_FOUND AND DBoW3_LIBRARIES)

        set(DBOW3_STATUS
            "Config (${DBoW3_LIBRARIES})")

        list(APPEND VIO_EXTRA_INCLUDE_DIRS
            ${DBoW3_INCLUDE_DIRS})

        list(APPEND VIO_EXTRA_LIBS
            ${DBoW3_LIBRARIES})

    else()

        set(DBOW3_LOCAL_ROOT
            "${PROJECT_SOURCE_DIR}/Thirdparty/DBoW3")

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
            HINTS
                "${DBOW3_LOCAL_ROOT}/install/lib"
                "${DBOW3_LOCAL_ROOT}/build/src"
                "${DBOW3_LOCAL_ROOT}/lib"
                /usr/local/lib
                /usr/lib
                /usr/lib/x86_64-linux-gnu
        )

        if(DBOW3_INCLUDE_DIR AND DBOW3_LIBRARY)

            set(DBOW3_STATUS
                "Manual (${DBOW3_LIBRARY})")

            list(APPEND VIO_EXTRA_INCLUDE_DIRS
                "${DBOW3_INCLUDE_DIR}")

            list(APPEND VIO_EXTRA_LIBS
                "${DBOW3_LIBRARY}")

            get_filename_component(DBOW3_LIB_DIR
                "${DBOW3_LIBRARY}" DIRECTORY)

            list(APPEND VIO_RPATH_DIRS
                "${DBOW3_LIB_DIR}")

        else()

            message(FATAL_ERROR
                "DBoW3 not found! "
                "Install DBoW3 or configure with -DENABLE_DBOW3=OFF."
            )

        endif()

    endif()

    list(APPEND VIO_COMPILE_DEFS
        USE_DBOW3)

endif()


# ==================================================
# Boost Serialization / OpenSSL
# Map Save / Load
# ==================================================

set(MAP_IO_STATUS "Disabled")

if(ENABLE_MAP_IO)

    find_package(Boost REQUIRED COMPONENTS
        serialization)

    find_package(OpenSSL REQUIRED)

    if(TARGET Boost::serialization)

        list(APPEND VIO_EXTRA_LIBS
            Boost::serialization)

    else()

        list(APPEND VIO_EXTRA_LIBS
            ${Boost_LIBRARIES})

        list(APPEND VIO_EXTRA_INCLUDE_DIRS
            ${Boost_INCLUDE_DIRS})

    endif()

    list(APPEND VIO_EXTRA_LIBS
        OpenSSL::Crypto)

    list(APPEND VIO_COMPILE_DEFS
        ENABLE_MAP_IO)

    set(MAP_IO_STATUS
        "Enabled")

endif()


# ==================================================
# VIO Core Sources
# ORB-SLAM3 Architecture + Ceres Backend
# ==================================================

set(VIO_CORE_SOURCES

    # --------------------------------------------------
    # System / Configuration
    # --------------------------------------------------
    src/System.cc
    src/Config.cc
    src/Settings.cc

    # --------------------------------------------------
    # Atlas / Map
    # --------------------------------------------------
    src/Atlas.cc
    src/Map.cc
    src/MapPoint.cc
    src/KeyFrame.cc
    src/KeyFrameDatabase.cc

    # --------------------------------------------------
    # Camera Models
    # --------------------------------------------------
    src/CameraModels/Pinhole.cpp
    src/CameraModels/KannalaBrandt8.cpp

    # --------------------------------------------------
    # Frame / Geometry
    # --------------------------------------------------
    src/Frame.cc
    src/Converter.cc
    src/GeometricTools.cc
    src/TwoViewReconstruction.cc

    # --------------------------------------------------
    # ORB Features
    # --------------------------------------------------
    src/ORBextractor.cc
    src/ORBmatcher.cc

    # --------------------------------------------------
    # Tracking / Mapping
    # --------------------------------------------------
    src/Tracking.cc
    src/LocalMapping.cc
    src/LoopClosing.cc

    # --------------------------------------------------
    # Optimization
    # --------------------------------------------------
    src/Optimizer.cc
    src/G2oTypes.cc
    src/OptimizableTypes.cpp
    src/MLPnPsolver.cpp
    src/Sim3Solver.cc

    # --------------------------------------------------
    # IMU
    # --------------------------------------------------
    src/ImuTypes.cc

    # --------------------------------------------------
    # Visualization
    # --------------------------------------------------
    src/Viewer.cc
    src/FrameDrawer.cc
    src/MapDrawer.cc

)

# ==================================================
# Check Source Files
# ==================================================

foreach(_source IN LISTS VIO_CORE_SOURCES)

    if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${_source}")

        message(FATAL_ERROR
            "Source file does not exist: ${_source}")

    endif()

endforeach()


# ==================================================
# VIO Core Library
# ==================================================

add_library(vio_core
    ${VIO_CORE_SOURCES}
)


# ==================================================
# Include Directories
# ==================================================

target_include_directories(vio_core
    PUBLIC
        "${PROJECT_SOURCE_DIR}/include"
)

target_include_directories(vio_core
    SYSTEM PUBLIC
        ${OpenCV_INCLUDE_DIRS}
        ${VIO_EXTRA_INCLUDE_DIRS}
)


# ==================================================
# Link Libraries
# ==================================================

target_link_libraries(vio_core
    PUBLIC
        ${OpenCV_LIBS}
        Eigen3::Eigen
        Ceres::ceres
        ${PANGOLIN_LIBRARIES}
        Threads::Threads
        ${VIO_EXTRA_LIBS}
)


# ==================================================
# Compile Definitions
# ==================================================

if(VIO_COMPILE_DEFS)

    target_compile_definitions(vio_core
        PUBLIC
            ${VIO_COMPILE_DEFS}
    )

endif()


# ==================================================
# Compile Options
# ==================================================

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")

    target_compile_options(vio_core
        PRIVATE
            -Wall
            -Wextra
            -Wpedantic
    )

endif()


# ==================================================
# Main Executable
# ==================================================

add_executable(VIO
    src/main.cc
)

target_link_libraries(VIO
    PRIVATE
        vio_core
)


# ==================================================
# Runtime Library Path
# ==================================================

if(VIO_RPATH_DIRS)

    list(REMOVE_DUPLICATES VIO_RPATH_DIRS)

endif()

set_target_properties(vio_core PROPERTIES
    BUILD_RPATH "${VIO_RPATH_DIRS}"
)

set_target_properties(VIO PROPERTIES
    BUILD_RPATH "$ORIGIN/../lib;${VIO_RPATH_DIRS}"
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
message(STATUS "Pangolin:  Enabled")
message(STATUS "DBoW3:     ${DBOW3_STATUS}")
message(STATUS "Map IO:    ${MAP_IO_STATUS}")

message(STATUS "C++:       ${CMAKE_CXX_STANDARD}")
message(STATUS "Build:     ${CMAKE_BUILD_TYPE}")

message(STATUS "Backend:   Ceres")
message(STATUS "Frontend:  ORB-SLAM3 Style")
message(STATUS "======================================")