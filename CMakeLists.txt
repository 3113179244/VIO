cmake_minimum_required(VERSION 3.16)

project(VIO)

# --------------------------------------------------
# C++ Configuration
# --------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_BUILD_TYPE Release)

# --------------------------------------------------
# Find Dependencies
# --------------------------------------------------
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(Threads REQUIRED)

# Pangolin: 兼容不同版本的 CMake 包
find_package(Pangolin QUIET CONFIG)

if(NOT Pangolin_FOUND)
    find_package(pangolin CONFIG REQUIRED)
endif()

# --------------------------------------------------
# Pangolin Target
# --------------------------------------------------
if(TARGET Pangolin::pangolin)
    set(PANGOLIN_LIBRARIES Pangolin::pangolin)
elseif(TARGET pangolin::pangolin)
    set(PANGOLIN_LIBRARIES pangolin::pangolin)
elseif(TARGET pangolin)
    set(PANGOLIN_LIBRARIES pangolin)
else()
    set(PANGOLIN_LIBRARIES ${Pangolin_LIBRARIES})
endif()

# --------------------------------------------------
# Include Directories
# --------------------------------------------------
include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS}
    ${Pangolin_INCLUDE_DIRS}
)

# --------------------------------------------------
# VIO Core Library
# --------------------------------------------------
add_library(vio_core
    src/System.cpp
    src/Parameters.cpp

    # Feature Tracking
    src/FeatureTracker.cpp
    src/FeatureManager.cpp
    src/Frame.cpp

    # IMU
    src/IMUPreintegration.cpp
    src/IMUFactor.cpp

    # Visual Optimization
    src/ProjectionFactor.cpp
    src/Estimator.cpp

    # Initialization
    src/Initializer.cpp

    # Marginalization
    src/MarginalizationFactor.cpp
    src/MarginalizationInfo.cpp

    # Utility
    src/Utility.cpp

    # Visualization
    src/Viewer.cpp
    src/MapDrawer.cpp
    src/FrameDrawer.cpp
)

target_link_libraries(vio_core
    PUBLIC
    ${OpenCV_LIBS}
    Eigen3::Eigen
    Ceres::ceres
    ${PANGOLIN_LIBRARIES}
    Threads::Threads
)

# --------------------------------------------------
# Main Executable
# --------------------------------------------------
add_executable(VIO
    src/main.cpp
)

target_link_libraries(VIO
    PRIVATE
    vio_core
)

# --------------------------------------------------
# Output Directories
# --------------------------------------------------
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY
    ${PROJECT_SOURCE_DIR}/bin
)

set(CMAKE_LIBRARY_OUTPUT_DIRECTORY
    ${PROJECT_SOURCE_DIR}/lib
)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY
    ${PROJECT_SOURCE_DIR}/lib
)

# --------------------------------------------------
# Compile Options
# --------------------------------------------------
target_compile_options(vio_core PRIVATE
    -Wall
    -Wextra
)

message(STATUS "OpenCV: ${OpenCV_VERSION}")
message(STATUS "VIO C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "VIO Configuration Completed")