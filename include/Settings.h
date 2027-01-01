#pragma once

#include <array>
#include <string>
#include <vector>

#include <Eigen/Core>


class Settings
{
public:

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // ==================================================
    // Camera Calibration
    // ==================================================

    struct CameraCalibration
    {
        std::string model;

        // Camera Intrinsics
        double fx = 0.0;
        double fy = 0.0;
        double cx = 0.0;
        double cy = 0.0;

        // Kannala-Brandt Distortion
        std::array<double, 4> distortion{{0.0, 0.0, 0.0, 0.0}};

        bool hasDistortion = false;

        // Image Overlapping Area
        int overlappingBegin = 0;
        int overlappingEnd = -1;

        // 转换成相机模型需要的参数排列
        // Pinhole:         [fx, fy, cx, cy]
        // KannalaBrandt8:  [fx, fy, cx, cy, k1, k2, k3, k4]
        std::vector<double> Parameters() const;
    };


    // ==================================================
    // IMU Parameters
    // ==================================================

    struct IMUParameters
    {
        // IMU to Camera1
        Eigen::Matrix4d T_b_c1 = Eigen::Matrix4d::Identity();

        // Measurement Noise
        double noiseGyro = 0.0;
        double noiseAcc = 0.0;

        // Bias Random Walk
        double gyroWalk = 0.0;
        double accWalk = 0.0;

        // IMU Frequency
        double frequency = 0.0;
    };


    // ==================================================
    // ORB Parameters
    // ==================================================

    struct ORBParameters
    {
        int nFeatures = 1000;

        float scaleFactor = 1.2f;

        int nLevels = 8;

        int iniThFAST = 20;

        int minThFAST = 7;
    };


    // ==================================================
    // Viewer Parameters
    // ==================================================

    struct ViewerParameters
    {
        float keyFrameSize = 0.05f;
        float keyFrameLineWidth = 1.0f;

        float graphLineWidth = 0.9f;

        float pointSize = 2.0f;

        float cameraSize = 0.08f;
        float cameraLineWidth = 3.0f;

        float viewpointX = 0.0f;
        float viewpointY = -0.7f;
        float viewpointZ = -3.5f;
        float viewpointF = 500.0f;
    };


public:

    // ==================================================
    // Constructor
    // ==================================================

    explicit Settings(const std::string& configFile);


    // 禁止拷贝，避免配置对象被意外复制
    Settings(const Settings&) = delete;

    Settings& operator=(const Settings&) = delete;


    // ==================================================
    // Camera Getters
    // ==================================================

    const CameraCalibration& Camera1() const noexcept
    {
        return camera1_;
    }

    const CameraCalibration& Camera2() const noexcept
    {
        return camera2_;
    }

    bool HasCamera2() const noexcept
    {
        return has_camera2_;
    }

    const Eigen::Matrix4d& T_c1_c2() const noexcept
    {
        return T_c1_c2_;
    }

    bool HasStereo() const noexcept
    {
        return has_camera2_ && has_stereo_transform_;
    }


    // ==================================================
    // Camera General Parameters
    // ==================================================

    int Width() const noexcept
    {
        return width_;
    }

    int Height() const noexcept
    {
        return height_;
    }

    double FPS() const noexcept
    {
        return fps_;
    }

    int RGB() const noexcept
    {
        return rgb_;
    }

    double ThDepth() const noexcept
    {
        return th_depth_;
    }


    // ==================================================
    // IMU Getters
    // ==================================================

    const IMUParameters& IMU() const noexcept
    {
        return imu_;
    }

    bool HasIMU() const noexcept
    {
        return has_imu_;
    }


    // ==================================================
    // ORB Getters
    // ==================================================

    const ORBParameters& ORB() const noexcept
    {
        return orb_;
    }


    // ==================================================
    // Viewer Getters
    // ==================================================

    const ViewerParameters& Viewer() const noexcept
    {
        return viewer_;
    }


    // ==================================================
    // Configuration Information
    // ==================================================

    const std::string& Version() const noexcept
    {
        return version_;
    }

    const std::string& ConfigFile() const noexcept
    {
        return config_file_;
    }


private:

    // ==================================================
    // Camera Configuration
    // ==================================================

    CameraCalibration camera1_;

    CameraCalibration camera2_;

    bool has_camera2_ = false;

    Eigen::Matrix4d T_c1_c2_ = Eigen::Matrix4d::Identity();

    bool has_stereo_transform_ = false;


    // ==================================================
    // Camera General Configuration
    // ==================================================

    int width_ = 0;

    int height_ = 0;

    double fps_ = 0.0;

    int rgb_ = 1;

    double th_depth_ = 40.0;


    // ==================================================
    // IMU Configuration
    // ==================================================

    IMUParameters imu_;

    bool has_imu_ = false;


    // ==================================================
    // ORB Configuration
    // ==================================================

    ORBParameters orb_;


    // ==================================================
    // Viewer Configuration
    // ==================================================

    ViewerParameters viewer_;


    // ==================================================
    // File Information
    // ==================================================

    std::string version_;

    std::string config_file_;
};