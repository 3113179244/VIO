cmake_minimum_required(VERSION 3.16)

project(VIO LANGUAGES CXX)

# ==================================================
# Build Options（构建选项）
# ==================================================

option(ENABLE_DBOW3
       "Enable DBoW3 place recognition and loop closing"
       ON)

option(ENABLE_MAP_IO
       "Enable Boost serialization and OpenSSL for map I/O"
       ON)

option(ENABLE_QT_GUI
       "Enable Qt GUI (integrated from QT/)"
       ON)

# ==================================================
# C++ Configuration（C++ 标准与默认构建类型）
# ==================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 生成 compile_commands.json 供 clangd / IDE 使用
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 单配置生成器未指定构建类型时默认为 Release
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
        "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()


# ==================================================
# Output Directories（产物输出至构建目录，避免污染源码树）
# ==================================================

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")


# ==================================================
# Extra Dependencies（汇总可选/回退依赖）
# ==================================================

set(VIO_EXTRA_INCLUDE_DIRS "")
set(VIO_EXTRA_LIBS "")
set(VIO_COMPILE_DEFS "")
set(VIO_RPATH_DIRS "")


# ==================================================
# OpenCV（图像处理与特征提取）
# 注：无桌面环境且确认不使用 cv::imshow 时可移除 highgui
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
# Eigen（线性代数库）
# ==================================================

find_package(Eigen3 3.3 REQUIRED NO_MODULE)


# ==================================================
# Ceres（唯一非线性优化后端，不依赖 g2o）
# ==================================================

find_package(Ceres REQUIRED)

list(APPEND VIO_COMPILE_DEFS
    USE_CERES
)


# ==================================================
# Threads（多线程支持）
# ==================================================

find_package(Threads REQUIRED)


# ==================================================
# Sophus（李群/李代数）
# 优先查找系统 Config 包，失败则回退到 Thirdparty/Sophus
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

    # 新版 Sophus 默认依赖 fmt；未找到时回退基础日志模式
    find_package(fmt QUIET)

    if(TARGET fmt::fmt)
        list(APPEND VIO_EXTRA_LIBS fmt::fmt)
    else()
        list(APPEND VIO_COMPILE_DEFS SOPHUS_USE_BASIC_LOGGING=1)
    endif()

else()

    message(FATAL_ERROR "Sophus not found!")

endif()


# ==================================================
# DBoW3（位置识别 / 重定位 / 回环检测）
# ==================================================

set(DBOW3_STATUS "Disabled")

if(ENABLE_DBOW3)

    find_package(DBoW3 QUIET CONFIG)

    if(TARGET DBoW3::DBoW3)

        set(DBOW3_STATUS "Config (DBoW3::DBoW3)")
        list(APPEND VIO_EXTRA_LIBS DBoW3::DBoW3)

    elseif(TARGET DBoW3)

        set(DBOW3_STATUS "Config (DBoW3)")
        list(APPEND VIO_EXTRA_LIBS DBoW3)

    elseif(DBoW3_FOUND AND DBoW3_LIBRARIES)

        set(DBOW3_STATUS "Config (${DBoW3_LIBRARIES})")
        list(APPEND VIO_EXTRA_INCLUDE_DIRS ${DBoW3_INCLUDE_DIRS})
        list(APPEND VIO_EXTRA_LIBS ${DBoW3_LIBRARIES})

        # 为非默认安装路径的动态库提取 RPATH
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

            set(DBOW3_STATUS "Manual (${DBOW3_LIBRARY})")
            list(APPEND VIO_EXTRA_INCLUDE_DIRS "${DBOW3_INCLUDE_DIR}")
            list(APPEND VIO_EXTRA_LIBS "${DBOW3_LIBRARY}")

            get_filename_component(DBOW3_LIB_DIR "${DBOW3_LIBRARY}" DIRECTORY)
            list(APPEND VIO_RPATH_DIRS "${DBOW3_LIB_DIR}")

        else()

            message(FATAL_ERROR
                "DBoW3 not found! "
                "Install DBoW3 or configure with -DENABLE_DBOW3=OFF."
            )

        endif()

    endif()

    list(APPEND VIO_COMPILE_DEFS USE_DBOW3)

endif()


# ==================================================
# Boost Serialization / OpenSSL（地图保存与加载）
# ==================================================

set(MAP_IO_STATUS "Disabled")

if(ENABLE_MAP_IO)

    find_package(Boost REQUIRED COMPONENTS serialization)
    find_package(OpenSSL REQUIRED)

    if(TARGET Boost::serialization)
        list(APPEND VIO_EXTRA_LIBS Boost::serialization)
    else()
        list(APPEND VIO_EXTRA_LIBS ${Boost_LIBRARIES})
        list(APPEND VIO_EXTRA_INCLUDE_DIRS ${Boost_INCLUDE_DIRS})
    endif()

    list(APPEND VIO_EXTRA_LIBS OpenSSL::Crypto)
    list(APPEND VIO_COMPILE_DEFS ENABLE_MAP_IO)

    set(MAP_IO_STATUS "Enabled")

endif()


# ==================================================
# VIO Core Sources
# ==================================================

set(VIO_CORE_SOURCES

    # --------------------------------------------------
    # System / Configuration / Utility
    # --------------------------------------------------
    src/System.cc
    src/Config.cc
    src/Settings.cc
    src/Utility.cpp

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
    # Optimization（Ceres）
    # --------------------------------------------------
    src/Optimizer.cc
    src/MLPnPsolver.cpp
    src/Sim3Solver.cc

    # --------------------------------------------------
    # IMU（类型、预积分与 Ceres 残差因子）
    # --------------------------------------------------
    src/ImuTypes.cc
    src/IMUPreintegration.cpp
    src/IMUFactor.cpp

    # --------------------------------------------------
    # 2D Frame Drawer（供前端显示帧特征）
    # --------------------------------------------------
    src/FrameDrawer.cc

)

# 配置阶段提前校验源文件是否存在
foreach(_source IN LISTS VIO_CORE_SOURCES)
    if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${_source}")
        message(FATAL_ERROR "Source file does not exist: ${_source}")
    endif()
endforeach()


# ==================================================
# VIO Core Library
# ==================================================

add_library(vio_core
    ${VIO_CORE_SOURCES}
)

# 仅对库目标开启 PIC，方便后续被动态库/插件链接
set_target_properties(vio_core PROPERTIES
    POSITION_INDEPENDENT_CODE ON
)

target_include_directories(vio_core
    PUBLIC
        "${PROJECT_SOURCE_DIR}/include"
)

# 第三方头文件标为 SYSTEM，屏蔽外部头文件在严格警告下的噪声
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
    target_compile_definitions(vio_core
        PUBLIC
            ${VIO_COMPILE_DEFS}
    )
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
# Main Executable
# ==================================================

add_executable(VIO
    src/main.cc
)

target_link_libraries(VIO
    PRIVATE
        vio_core
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    # 不强加 -Wpedantic，避免部分 Qt 头文件产生额外警告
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

# 仅在 vio_core 编译为动态库（如 -DBUILD_SHARED_LIBS=ON）时设置 RPATH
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
# Qt GUI（可选，直接集成到 bin/VIO，替代 Pangolin）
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
        # 若 Qt5 代码中使用了旧版 QGLWidget，自动补全链接 Qt5::OpenGL
        find_package(Qt5 QUIET COMPONENTS OpenGL)
        if(TARGET Qt5::OpenGL)
            list(APPEND VIO_QT_LIBS Qt5::OpenGL)
        endif()
    endif()

    find_package(OpenGL REQUIRED)

    set(VIO_GUI_DIR "${PROJECT_SOURCE_DIR}/QT")

    set(VIO_GUI_SOURCES
        "${VIO_GUI_DIR}/Viewer.h"           # 主窗口：整体布局、状态栏、按钮与 30Hz 定时器
        "${VIO_GUI_DIR}/Viewer.cc"          # 主窗口实现（对应原 MainWindow）
        "${VIO_GUI_DIR}/MapDrawer.h"        # 3D 渲染控件：地图点、关键帧、轨迹与视角交互
        "${VIO_GUI_DIR}/MapDrawer.cc"       # 3D OpenGL 绘制实现（对应原 MapGLWidget）
        "${VIO_GUI_DIR}/ImageViewer.h"      # 2D 图像控件：显示带特征点的跟踪帧画面
        "${VIO_GUI_DIR}/ImageViewer.cc"     # 2D 图像绘制与 Mat->QImage 转换（对应原 ImageViewWidget）
        "${VIO_GUI_DIR}/ViewerAdapter.h"    # 数据适配层：供算法线程推送帧与地图数据
        "${VIO_GUI_DIR}/ViewerAdapter.cc"   # 适配层实现，打包 Telemetry 写入中转站（对应原 VioAdapter）
        "${VIO_GUI_DIR}/ViewerData.h"       # 线程安全中转站：快照数据、状态枚举与控制回调（对应原 VisualDataBridge）
    )

    foreach(_source IN LISTS VIO_GUI_SOURCES)
        if(NOT EXISTS "${_source}")
            message(FATAL_ERROR
                "Qt GUI source file does not exist: ${_source}\n"
                "Check the QT/ directory or configure with -DENABLE_QT_GUI=OFF.")
        endif()
    endforeach()

    target_sources(VIO PRIVATE ${VIO_GUI_SOURCES})
    target_include_directories(VIO PRIVATE "${VIO_GUI_DIR}")
    target_link_libraries(VIO PRIVATE ${VIO_QT_LIBS} OpenGL::GL)
    target_compile_definitions(VIO PRIVATE USE_QT_GUI)

    set_target_properties(VIO PROPERTIES
        AUTOMOC ON
        AUTOUIC ON
        AUTORCC ON
    )

    set(QT_GUI_STATUS "Enabled (Qt${QT_VERSION_MAJOR}, integrated into bin/VIO)")

endif()


# ==================================================
# Install Rules（安装规则）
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
message(STATUS "DBoW3:     ${DBOW3_STATUS}")
message(STATUS "Map IO:    ${MAP_IO_STATUS}")
message(STATUS "Qt GUI:    ${QT_GUI_STATUS}")
message(STATUS "C++:       ${CMAKE_CXX_STANDARD}")
message(STATUS "Build:     ${CMAKE_BUILD_TYPE}")
message(STATUS "Output:    ${CMAKE_BINARY_DIR}")
message(STATUS "Backend:   Ceres (no g2o)")
message(STATUS "Frontend:  ORB-SLAM3 Style (no Pangolin)")
message(STATUS "======================================")