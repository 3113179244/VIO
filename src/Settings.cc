#include "Settings.h"
#include <Eigen/LU>

#include <cmath>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>
#include <iostream>

// ==================================================
// Check Whether Configuration Key Exists
// ==================================================

bool HasKey(const cv::FileStorage& fs,
            const std::string& key)
{
    return !fs[key].empty();
}


// ==================================================
// Read Required Double
// ==================================================

double ReadDouble(const cv::FileStorage& fs,
                  const std::string& key)
{
    const cv::FileNode node = fs[key];

    if (node.empty())
    {
        throw std::runtime_error(
            "Missing configuration key: " + key);
    }

    double value = 0.0;

    node >> value;

    if (!std::isfinite(value))
    {
        throw std::runtime_error(
            "Invalid configuration value: " + key);
    }

    return value;
}


// ==================================================
// Read Optional Double
// ==================================================

double ReadDouble(const cv::FileStorage& fs,
                  const std::string& key,
                  double defaultValue)
{
    if (!HasKey(fs, key))
        return defaultValue;

    return ReadDouble(fs, key);
}


// ==================================================
// Read Required Integer
// ==================================================

int ReadInt(const cv::FileStorage& fs,
            const std::string& key)
{
    const double value = ReadDouble(fs, key);

    if (std::floor(value) != value)
    {
        throw std::runtime_error(
            "Expected integer configuration: " + key);
    }

    return static_cast<int>(value);
}


// ==================================================
// Read Optional Integer
// ==================================================

int ReadInt(const cv::FileStorage& fs,
            const std::string& key,
            int defaultValue)
{
    if (!HasKey(fs, key))
        return defaultValue;

    return ReadInt(fs, key);
}


// ==================================================
// Read Required String
// ==================================================

std::string ReadString(const cv::FileStorage& fs,
                       const std::string& key)
{
    const cv::FileNode node = fs[key];

    if (node.empty())
    {
        throw std::runtime_error(
            "Missing configuration key: " + key);
    }

    std::string value;

    node >> value;

    return value;
}


// ==================================================
// Read Optional String
// ==================================================

std::string ReadString(const cv::FileStorage& fs,
                       const std::string& key,
                       const std::string& defaultValue)
{
    if (!HasKey(fs, key))
        return defaultValue;

    return ReadString(fs, key);
}


// ==================================================
// Read 4x4 Transformation Matrix
// ==================================================

Eigen::Matrix4d ReadMatrix4d(
    const cv::FileStorage& fs,
    const std::string& key)
{
    cv::Mat matrix;

    fs[key] >> matrix;

    if (matrix.empty() ||
        matrix.rows != 4 ||
        matrix.cols != 4)
    {
        throw std::runtime_error(
            "Invalid transformation matrix: " + key);
    }

    cv::Mat matrix64;

    matrix.convertTo(matrix64, CV_64F);

    Eigen::Matrix4d T;

    for (int r = 0; r < 4; ++r)
    {
        for (int c = 0; c < 4; ++c)
        {
            T(r, c) = matrix64.at<double>(r, c);
        }
    }

    return T;
}


// ==================================================
// Validate Rigid Transformation
// ==================================================

void ValidateTransform(const Eigen::Matrix4d& T,
                       const std::string& name)
{
    if (!T.allFinite())
    {
        throw std::runtime_error(
            "Non-finite transformation: " + name);
    }

    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);

    const Eigen::Matrix3d error =
        R.transpose() * R -
        Eigen::Matrix3d::Identity();

    if (error.norm() > 1e-2 ||
        std::abs(R.determinant() - 1.0) > 1e-2)
    {
        throw std::runtime_error(
            "Invalid rotation matrix: " + name);
    }

    const Eigen::RowVector4d expected(
        0.0, 0.0, 0.0, 1.0);

    if ((T.row(3) - expected).norm() > 1e-6)
    {
        throw std::runtime_error(
            "Invalid homogeneous transformation: " + name);
    }
}


// ==================================================
// Read Camera Calibration
// ==================================================

Settings::CameraCalibration ReadCamera(
    const cv::FileStorage& fs,
    const std::string& prefix,
    const std::string& model,
    int imageWidth)
{
    Settings::CameraCalibration camera;

    camera.model = model;

    camera.fx = ReadDouble(fs, prefix + ".fx");

    camera.fy = ReadDouble(fs, prefix + ".fy");

    camera.cx = ReadDouble(fs, prefix + ".cx");

    camera.cy = ReadDouble(fs, prefix + ".cy");


    // Kannala-Brandt8
    if (model == "KannalaBrandt8")
    {
        camera.distortion[0] =
            ReadDouble(fs, prefix + ".k1");

        camera.distortion[1] =
            ReadDouble(fs, prefix + ".k2");

        camera.distortion[2] =
            ReadDouble(fs, prefix + ".k3");

        camera.distortion[3] =
            ReadDouble(fs, prefix + ".k4");

        camera.hasDistortion = true;
    }

    // Pinhole
    else if (model == "Pinhole")
    {
        camera.hasDistortion = false;
    }

    else
    {
        throw std::runtime_error(
            "Unsupported camera model: " + model);
    }


    // Overlapping Area

    camera.overlappingBegin =
        ReadInt(fs, prefix + ".overlappingBegin", 0);

    camera.overlappingEnd =
        ReadInt(fs, prefix + ".overlappingEnd",
                imageWidth - 1);


    // Validate Intrinsics

    if (camera.fx <= 0.0 ||
        camera.fy <= 0.0 ||
        !std::isfinite(camera.cx) ||
        !std::isfinite(camera.cy))
    {
        throw std::runtime_error(
            "Invalid camera intrinsics: " + prefix);
    }

    if (camera.overlappingBegin < 0 ||
        camera.overlappingEnd < camera.overlappingBegin ||
        camera.overlappingEnd >= imageWidth)
    {
        throw std::runtime_error(
            "Invalid camera overlapping area: " + prefix);
    }

    return camera;
}


// ==================================================
// Camera Parameters
// ==================================================

std::vector<double>
Settings::CameraCalibration::Parameters() const
{
    std::vector<double> params =
    {
        fx, fy, cx, cy
    };

    if (model == "KannalaBrandt8")
    {
        params.insert(
            params.end(),
            distortion.begin(),
            distortion.end());
    }

    return params;
}


// ==================================================
// Settings Constructor
// ==================================================

Settings::Settings(const std::string& configFile)
    : config_file_(configFile)
{
    cv::FileStorage fs(
        configFile,
        cv::FileStorage::READ);

    if (!fs.isOpened())
    {
        throw std::runtime_error(
            "Cannot open settings file: " + configFile);
    }


    // ==================================================
    // File Information
    // ==================================================

    version_ = ReadString(
        fs, "File.version", "1.0");


    // ==================================================
    // Camera Model
    // ==================================================

    const std::string cameraType =
        ReadString(fs, "Camera.type");


    // ==================================================
    // Image Configuration
    // ==================================================

    width_ = ReadInt(fs, "Camera.width");

    height_ = ReadInt(fs, "Camera.height");

    fps_ = ReadDouble(fs, "Camera.fps");

    rgb_ = ReadInt(fs, "Camera.RGB", 1);


    if (width_ <= 0 || height_ <= 0 || fps_ <= 0.0)
    {
        throw std::runtime_error(
            "Invalid camera image configuration.");
    }

    if (rgb_ != 0 && rgb_ != 1)
    {
        throw std::runtime_error(
            "Camera.RGB must be 0 or 1.");
    }


    // ==================================================
    // Camera 1
    // ==================================================

    camera1_ = ReadCamera(
        fs,
        "Camera1",
        cameraType,
        width_);


    // ==================================================
    // Camera 2
    // ==================================================

    has_camera2_ = HasKey(fs, "Camera2.fx");

    if (has_camera2_)
    {
        camera2_ = ReadCamera(
            fs,
            "Camera2",
            cameraType,
            width_);
    }


    // ==================================================
    // Stereo Configuration
    // ==================================================

    th_depth_ = ReadDouble(
        fs,
        "Stereo.ThDepth",
        40.0);


    if (th_depth_ <= 0.0)
    {
        throw std::runtime_error(
            "Stereo.ThDepth must be positive.");
    }


    // Right Camera -> Left Camera

    has_stereo_transform_ =
        HasKey(fs, "Stereo.T_c1_c2");

    if (has_stereo_transform_)
    {
        if (!has_camera2_)
        {
            throw std::runtime_error(
                "Stereo transformation exists but Camera2 is missing.");
        }

        T_c1_c2_ = ReadMatrix4d(
            fs,
            "Stereo.T_c1_c2");

        ValidateTransform(
            T_c1_c2_,
            "Stereo.T_c1_c2");
    }


    // ==================================================
    // IMU Configuration
    // ==================================================

    has_imu_ = HasKey(fs, "IMU.T_b_c1");

    if (has_imu_)
    {
        imu_.T_b_c1 = ReadMatrix4d(
            fs,
            "IMU.T_b_c1");

        ValidateTransform(
            imu_.T_b_c1,
            "IMU.T_b_c1");


        imu_.noiseGyro =
            ReadDouble(fs, "IMU.NoiseGyro");

        imu_.noiseAcc =
            ReadDouble(fs, "IMU.NoiseAcc");

        imu_.gyroWalk =
            ReadDouble(fs, "IMU.GyroWalk");

        imu_.accWalk =
            ReadDouble(fs, "IMU.AccWalk");

        imu_.frequency =
            ReadDouble(fs, "IMU.Frequency");


        if (imu_.noiseGyro <= 0.0 ||
            imu_.noiseAcc <= 0.0 ||
            imu_.gyroWalk <= 0.0 ||
            imu_.accWalk <= 0.0 ||
            imu_.frequency <= 0.0)
        {
            throw std::runtime_error(
                "Invalid IMU parameters.");
        }
    }


    // ==================================================
    // ORB Parameters
    // ==================================================

    orb_.nFeatures = ReadInt(
        fs,
        "ORBextractor.nFeatures",
        1000);

    orb_.scaleFactor = static_cast<float>(
        ReadDouble(
            fs,
            "ORBextractor.scaleFactor",
            1.2));

    orb_.nLevels = ReadInt(
        fs,
        "ORBextractor.nLevels",
        8);

    orb_.iniThFAST = ReadInt(
        fs,
        "ORBextractor.iniThFAST",
        20);

    orb_.minThFAST = ReadInt(
        fs,
        "ORBextractor.minThFAST",
        7);


    if (orb_.nFeatures <= 0 ||
        orb_.scaleFactor <= 1.0f ||
        orb_.nLevels <= 0 ||
        orb_.iniThFAST < 0 ||
        orb_.iniThFAST > 255 ||
        orb_.minThFAST < 0 ||
        orb_.minThFAST > 255)
    {
        throw std::runtime_error(
            "Invalid ORB extractor parameters.");
    }


    // ==================================================
    // Viewer Parameters
    // ==================================================

    viewer_.keyFrameSize = static_cast<float>(
        ReadDouble(fs, "Viewer.KeyFrameSize",
                   viewer_.keyFrameSize));

    viewer_.keyFrameLineWidth = static_cast<float>(
        ReadDouble(fs, "Viewer.KeyFrameLineWidth",
                   viewer_.keyFrameLineWidth));

    viewer_.graphLineWidth = static_cast<float>(
        ReadDouble(fs, "Viewer.GraphLineWidth",
                   viewer_.graphLineWidth));

    viewer_.pointSize = static_cast<float>(
        ReadDouble(fs, "Viewer.PointSize",
                   viewer_.pointSize));

    viewer_.cameraSize = static_cast<float>(
        ReadDouble(fs, "Viewer.CameraSize",
                   viewer_.cameraSize));

    viewer_.cameraLineWidth = static_cast<float>(
        ReadDouble(fs, "Viewer.CameraLineWidth",
                   viewer_.cameraLineWidth));


    viewer_.viewpointX = static_cast<float>(
        ReadDouble(fs, "Viewer.ViewpointX",
                   viewer_.viewpointX));

    viewer_.viewpointY = static_cast<float>(
        ReadDouble(fs, "Viewer.ViewpointY",
                   viewer_.viewpointY));

    viewer_.viewpointZ = static_cast<float>(
        ReadDouble(fs, "Viewer.ViewpointZ",
                   viewer_.viewpointZ));

    viewer_.viewpointF = static_cast<float>(
        ReadDouble(fs, "Viewer.ViewpointF",
                   viewer_.viewpointF));


    if (viewer_.keyFrameSize <= 0.0f ||
        viewer_.pointSize <= 0.0f ||
        viewer_.cameraSize <= 0.0f ||
        viewer_.viewpointF <= 0.0f)
    {
        throw std::runtime_error(
            "Invalid Viewer parameters.");
    }


    // ==================================================
    // Initialization Finished
    // ==================================================

    std::cout
        << "\n========== Settings ==========\n"
        << "Config: " << config_file_ << "\n"
        << "Version: " << version_ << "\n"
        << "Camera Model: " << cameraType << "\n"
        << "Image Size: " << width_
        << " x " << height_ << "\n"
        << "FPS: " << fps_ << "\n"
        << "Stereo: " << (HasStereo() ? "Yes" : "No") << "\n"
        << "IMU: " << (HasIMU() ? "Yes" : "No") << "\n"
        << "ORB Features: " << orb_.nFeatures << "\n"
        << "ORB Levels: " << orb_.nLevels << "\n"
        << "==============================\n\n";
}