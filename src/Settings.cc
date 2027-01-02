#include "Settings.h"

#include <Eigen/LU>
#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

static constexpr double kRotationOrthoTolerance = 1e-2;
static constexpr double kHomogeneousTolerance = 1e-6;
static constexpr double kDefaultThDepth = 40.0;
static constexpr int kDefaultRgbOrder = 1;
static constexpr int kDefaultOrbFeatures = 1000;
static constexpr double kDefaultOrbScaleFactor = 1.2;
static constexpr int kDefaultOrbLevels = 8;
static constexpr int kDefaultIniThFast = 20;
static constexpr int kDefaultMinThFast = 7;

/**
 * @brief 检查 YAML 配置中是否存在指定键。
 * @param fs 已打开的 OpenCV FileStorage 对象。
 * @param key 配置键名。
 * @return 键存在且非空时返回 true。
 */
static bool HasKey(const cv::FileStorage &fs, const std::string &key)
{
    return !fs[key].empty();
}

/**
 * @brief 读取必填的有限浮点参数。
 * @param fs 已打开的 FileStorage 对象。
 * @param key 配置键名。
 * @return 读取到的有限 double 数值。
 * @throws std::runtime_error 当键缺失、类型非数值或结果非有限时抛出。
 */
static double ReadDouble(const cv::FileStorage &fs, const std::string &key)
{
    const cv::FileNode node = fs[key];
    if (node.empty())
        throw std::runtime_error("[ERROR][Settings] Missing configuration key: " + key);

    if (!node.isInt() && !node.isReal())
        throw std::runtime_error("[ERROR][Settings] Expected numeric value for key: " + key);

    double value = 0.0;
    node >> value;

    if (!std::isfinite(value))
        throw std::runtime_error("[ERROR][Settings] Non-finite value for key: " + key);

    return value;
}

/**
 * @brief 读取可选的有限浮点参数，不存在时返回默认值。
 * @param fs 已打开的 FileStorage 对象。
 * @param key 配置键名。
 * @param defaultValue 键缺失时返回的默认值。
 * @return 配置值或默认值。
 */
static double ReadDouble(const cv::FileStorage &fs,
                         const std::string &key,
                         double defaultValue)
{
    return HasKey(fs, key) ? ReadDouble(fs, key) : defaultValue;
}

/**
 * @brief 读取必填的整数参数。
 * @param fs 已打开的 FileStorage 对象。
 * @param key 配置键名。
 * @return 读取到的整数值。
 * @throws std::runtime_error 当键缺失、非整数或超出 int 范围时抛出。
 */
static int ReadInt(const cv::FileStorage &fs, const std::string &key)
{
    const double value = ReadDouble(fs, key);
    if (std::floor(value) != value ||
        value < static_cast<double>(std::numeric_limits<int>::min()) ||
        value > static_cast<double>(std::numeric_limits<int>::max()))
    {
        throw std::runtime_error("[ERROR][Settings] Expected integer value for key: " + key);
    }

    return static_cast<int>(value);
}

/**
 * @brief 读取可选的整数参数，不存在时返回默认值。
 * @param fs 已打开的 FileStorage 对象。
 * @param key 配置键名。
 * @param defaultValue 键缺失时返回的默认值。
 * @return 配置值或默认值。
 */
static int ReadInt(const cv::FileStorage &fs, const std::string &key, int defaultValue)
{
    return HasKey(fs, key) ? ReadInt(fs, key) : defaultValue;
}

/**
 * @brief 读取必填的非空字符串参数。
 * @param fs 已打开的 FileStorage 对象。
 * @param key 配置键名。
 * @return 读取到的字符串。
 * @throws std::runtime_error 当键缺失、类型非字符串或内容为空时抛出。
 */
static std::string ReadString(const cv::FileStorage &fs, const std::string &key)
{
    const cv::FileNode node = fs[key];
    if (node.empty())
        throw std::runtime_error("[ERROR][Settings] Missing configuration key: " + key);

    if (!node.isString())
        throw std::runtime_error("[ERROR][Settings] Expected string value for key: " + key);

    std::string value;
    node >> value;

    if (value.empty())
        throw std::runtime_error("[ERROR][Settings] Empty string value for key: " + key);

    return value;
}

/**
 * @brief 读取可选的字符串参数，不存在时返回默认值。
 * @param fs 已打开的 FileStorage 对象。
 * @param key 配置键名。
 * @param defaultValue 键缺失时返回的默认值。
 * @return 配置值或默认值。
 */
static std::string ReadString(const cv::FileStorage &fs,
                              const std::string &key,
                              const std::string &defaultValue)
{
    return HasKey(fs, key) ? ReadString(fs, key) : defaultValue;
}

/**
 * @brief 读取 4x4 齐次变换矩阵并转换为 double 精度 Eigen 矩阵。
 * @param fs 已打开的 FileStorage 对象。
 * @param key 配置键名。
 * @return 4x4 变换矩阵。
 * @throws std::runtime_error 当矩阵缺失、读取异常或维度不为 4x4 时抛出。
 */
static Eigen::Matrix4d ReadMatrix4d(const cv::FileStorage &fs, const std::string &key)
{
    const cv::FileNode node = fs[key];
    if (node.empty())
        throw std::runtime_error("[ERROR][Settings] Missing transformation matrix: " + key);

    cv::Mat matrix;
    try
    {
        node >> matrix;
    }
    catch (const cv::Exception &e)
    {
        throw std::runtime_error(
            "[ERROR][Settings] Failed to read matrix for key: " + key + " (" + e.what() + ")");
    }

    if (matrix.empty() || matrix.rows != 4 || matrix.cols != 4)
        throw std::runtime_error("[ERROR][Settings] Expected 4x4 transformation matrix: " + key);

    cv::Mat matrix64;
    matrix.convertTo(matrix64, CV_64F);

    Eigen::Matrix4d T;
    for (int r = 0; r < 4; ++r)
    {
        for (int c = 0; c < 4; ++c)
            T(r, c) = matrix64.at<double>(r, c);
    }

    return T;
}

/**
 * @brief 校验 4x4 矩阵是否为合法的 SE(3) 刚体变换矩阵。
 * @param T 待校验矩阵。
 * @param name 用于报错上下文的参数名。
 * @throws std::runtime_error 当矩阵含非有限值、旋转非正交或底行不为 [0, 0, 0, 1] 时抛出。
 */
static void ValidateTransform(const Eigen::Matrix4d &T, const std::string &name)
{
    if (!T.allFinite())
        throw std::runtime_error("[ERROR][Settings] Non-finite transformation: " + name);

    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Matrix3d orthoError = R.transpose() * R - Eigen::Matrix3d::Identity();

    if (orthoError.norm() > kRotationOrthoTolerance ||
        std::abs(R.determinant() - 1.0) > kRotationOrthoTolerance)
    {
        throw std::runtime_error("[ERROR][Settings] Invalid rotation block in: " + name);
    }

    const Eigen::RowVector4d expectedLastRow(0.0, 0.0, 0.0, 1.0);
    if ((T.row(3) - expectedLastRow).norm() > kHomogeneousTolerance)
        throw std::runtime_error("[ERROR][Settings] Invalid homogeneous row in: " + name);
}

/**
 * @brief 读取并校验单个相机的内参、畸变与重叠区配置。
 * @param fs 已打开的 FileStorage 对象。
 * @param prefix 相机键前缀（例如 "Camera1"、"Camera2"）。
 * @param model 相机模型名称（"Pinhole" 或 "KannalaBrandt8"）。
 * @param imageWidth 图像宽度（pixel），用于校验重叠区上限。
 * @return 解析并校验通过的 CameraCalibration 结构体。
 * @throws std::runtime_error 当模型不支持、内参非正或重叠区越界时抛出。
 */
static Settings::CameraCalibration ReadCamera(
    const cv::FileStorage &fs,
    const std::string &prefix,
    const std::string &model,
    int imageWidth)
{
    Settings::CameraCalibration camera;
    camera.msModel = model;

    camera.mFx = ReadDouble(fs, prefix + ".fx");
    camera.mFy = ReadDouble(fs, prefix + ".fy");
    camera.mCx = ReadDouble(fs, prefix + ".cx");
    camera.mCy = ReadDouble(fs, prefix + ".cy");

    if (model == "KannalaBrandt8")
    {
        camera.mDistortion[0] = ReadDouble(fs, prefix + ".k1");
        camera.mDistortion[1] = ReadDouble(fs, prefix + ".k2");
        camera.mDistortion[2] = ReadDouble(fs, prefix + ".k3");
        camera.mDistortion[3] = ReadDouble(fs, prefix + ".k4");
        camera.mbHasDistortion = true;
    }
    else if (model == "Pinhole")
    {
        camera.mbHasDistortion = false;
    }
    else
    {
        throw std::runtime_error("[ERROR][Settings] Unsupported camera model: " + model);
    }

    camera.mnOverlappingBegin = ReadInt(fs, prefix + ".overlappingBegin", 0);
    camera.mnOverlappingEnd = ReadInt(fs, prefix + ".overlappingEnd", imageWidth - 1);

    if (camera.mFx <= 0.0 || camera.mFy <= 0.0)
        throw std::runtime_error("[ERROR][Settings] Focal lengths must be positive: " + prefix);

    if (camera.mnOverlappingBegin < 0 ||
        camera.mnOverlappingEnd < camera.mnOverlappingBegin ||
        camera.mnOverlappingEnd >= imageWidth)
    {
        throw std::runtime_error("[ERROR][Settings] Invalid overlapping area: " + prefix);
    }

    return camera;
}

std::vector<double> Settings::CameraCalibration::GetParameters() const
{
    std::vector<double> params = {mFx, mFy, mCx, mCy};
    if (msModel == "KannalaBrandt8")
        params.insert(params.end(), mDistortion.begin(), mDistortion.end());

    return params;
}

Settings::Settings(const std::string &configFile)
    : msConfigFile(configFile)
{
    cv::FileStorage fs(configFile, cv::FileStorage::READ);
    if (!fs.isOpened())
        throw std::runtime_error("[ERROR][Settings] Cannot open settings file: " + configFile);

    msVersion = ReadString(fs, "File.version", "1.0");
    const std::string cameraType = ReadString(fs, "Camera.type");

    // 图像通用参数
    mnWidth = ReadInt(fs, "Camera.width");
    mnHeight = ReadInt(fs, "Camera.height");
    mFps = ReadDouble(fs, "Camera.fps");
    mnRgb = ReadInt(fs, "Camera.RGB", kDefaultRgbOrder);

    if (mnWidth <= 0 || mnHeight <= 0 || mFps <= 0.0)
        throw std::runtime_error("[ERROR][Settings] Invalid image size or FPS configuration.");

    if (mnRgb != 0 && mnRgb != 1)
        throw std::runtime_error("[ERROR][Settings] Camera.RGB must be 0 (BGR) or 1 (RGB).");

    // Camera1 / Camera2 标定
    mCamera1 = ReadCamera(fs, "Camera1", cameraType, mnWidth);

    mbHasCamera2 = HasKey(fs, "Camera2.fx");
    if (mbHasCamera2)
        mCamera2 = ReadCamera(fs, "Camera2", cameraType, mnWidth);

    // 双目配置
    mThDepth = ReadDouble(fs, "Stereo.ThDepth", kDefaultThDepth);
    if (mThDepth <= 0.0)
        throw std::runtime_error("[ERROR][Settings] Stereo.ThDepth must be positive.");

    mbHasStereoTransform = HasKey(fs, "Stereo.T_c1_c2");
    if (mbHasStereoTransform)
    {
        if (!mbHasCamera2)
        {
            throw std::runtime_error(
                "[ERROR][Settings] Stereo.T_c1_c2 is specified but Camera2 is missing.");
        }

        mTc1c2 = ReadMatrix4d(fs, "Stereo.T_c1_c2");
        ValidateTransform(mTc1c2, "Stereo.T_c1_c2");
    }

    // IMU 参数
    mbHasImu = HasKey(fs, "IMU.T_b_c1");
    if (mbHasImu)
    {
        mImu.mTbc1 = ReadMatrix4d(fs, "IMU.T_b_c1");
        ValidateTransform(mImu.mTbc1, "IMU.T_b_c1");

        mImu.mNoiseGyro = ReadDouble(fs, "IMU.NoiseGyro");
        mImu.mNoiseAcc = ReadDouble(fs, "IMU.NoiseAcc");
        mImu.mGyroWalk = ReadDouble(fs, "IMU.GyroWalk");
        mImu.mAccWalk = ReadDouble(fs, "IMU.AccWalk");
        mImu.mFrequency = ReadDouble(fs, "IMU.Frequency");

        if (mImu.mNoiseGyro <= 0.0 ||
            mImu.mNoiseAcc <= 0.0 ||
            mImu.mGyroWalk <= 0.0 ||
            mImu.mAccWalk <= 0.0 ||
            mImu.mFrequency <= 0.0)
        {
            throw std::runtime_error("[ERROR][Settings] All IMU noise and frequency values must be positive.");
        }
    }

    // ORB 特征提取参数
    mOrb.mnFeatures = ReadInt(fs, "ORBextractor.nFeatures", kDefaultOrbFeatures);
    mOrb.mfScaleFactor = static_cast<float>(
        ReadDouble(fs, "ORBextractor.scaleFactor", kDefaultOrbScaleFactor));
    mOrb.mnLevels = ReadInt(fs, "ORBextractor.nLevels", kDefaultOrbLevels);
    mOrb.mnIniThFast = ReadInt(fs, "ORBextractor.iniThFAST", kDefaultIniThFast);
    mOrb.mnMinThFast = ReadInt(fs, "ORBextractor.minThFAST", kDefaultMinThFast);

    if (mOrb.mnFeatures <= 0 ||
        mOrb.mfScaleFactor <= 1.0f ||
        mOrb.mnLevels <= 0 ||
        mOrb.mnIniThFast < 0 || mOrb.mnIniThFast > 255 ||
        mOrb.mnMinThFast < 0 || mOrb.mnMinThFast > 255)
    {
        throw std::runtime_error("[ERROR][Settings] Invalid ORB extractor parameters.");
    }

    // 可视化参数
    mViewer.mfKeyFrameSize = static_cast<float>(
        ReadDouble(fs, "Viewer.KeyFrameSize", mViewer.mfKeyFrameSize));
    mViewer.mfKeyFrameLineWidth = static_cast<float>(
        ReadDouble(fs, "Viewer.KeyFrameLineWidth", mViewer.mfKeyFrameLineWidth));
    mViewer.mfGraphLineWidth = static_cast<float>(
        ReadDouble(fs, "Viewer.GraphLineWidth", mViewer.mfGraphLineWidth));
    mViewer.mfPointSize = static_cast<float>(
        ReadDouble(fs, "Viewer.PointSize", mViewer.mfPointSize));
    mViewer.mfCameraSize = static_cast<float>(
        ReadDouble(fs, "Viewer.CameraSize", mViewer.mfCameraSize));
    mViewer.mfCameraLineWidth = static_cast<float>(
        ReadDouble(fs, "Viewer.CameraLineWidth", mViewer.mfCameraLineWidth));
    mViewer.mfViewpointX = static_cast<float>(
        ReadDouble(fs, "Viewer.ViewpointX", mViewer.mfViewpointX));
    mViewer.mfViewpointY = static_cast<float>(
        ReadDouble(fs, "Viewer.ViewpointY", mViewer.mfViewpointY));
    mViewer.mfViewpointZ = static_cast<float>(
        ReadDouble(fs, "Viewer.ViewpointZ", mViewer.mfViewpointZ));
    mViewer.mfViewpointF = static_cast<float>(
        ReadDouble(fs, "Viewer.ViewpointF", mViewer.mfViewpointF));

    if (mViewer.mfKeyFrameSize <= 0.0f ||
        mViewer.mfKeyFrameLineWidth <= 0.0f ||
        mViewer.mfGraphLineWidth <= 0.0f ||
        mViewer.mfPointSize <= 0.0f ||
        mViewer.mfCameraSize <= 0.0f ||
        mViewer.mfCameraLineWidth <= 0.0f ||
        mViewer.mfViewpointF <= 0.0f)
    {
        throw std::runtime_error("[ERROR][Settings] Invalid Viewer parameters.");
    }
}