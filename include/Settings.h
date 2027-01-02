#ifndef VIO_SETTINGS_H
#define VIO_SETTINGS_H

#include <Eigen/Core>

#include <array>
#include <string>
#include <vector>

/**
 * @brief YAML 配置文件解析与参数校验模块，向系统各模块提供类型安全的只读参数。
 */
class Settings
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * @brief 单个相机的内参、畸变及双目重叠区域参数。
     */
    struct CameraCalibration
    {
        std::string msModel;

        double mFx = 0.0;  // 焦距 x（pixel）
        double mFy = 0.0;  // 焦距 y（pixel）
        double mCx = 0.0;  // 主点 x（pixel）
        double mCy = 0.0;  // 主点 y（pixel）

        // Kannala-Brandt 畸变系数：[k1, k2, k3, k4]（无量纲）
        std::array<double, 4> mDistortion = {0.0, 0.0, 0.0, 0.0};
        bool mbHasDistortion = false;

        // 图像水平重叠区范围（pixel，[0, width - 1]）
        int mnOverlappingBegin = 0;
        int mnOverlappingEnd = -1;

        /**
         * @brief 按相机模型约定打包参数列表。
         * @return Pinhole: [fx, fy, cx, cy]；KannalaBrandt8: [fx, fy, cx, cy, k1, k2, k3, k4]。
         */
        std::vector<double> GetParameters() const;
    };

    /**
     * @brief IMU 外参、噪声密度、偏置随机游走及采样频率参数。
     */
    struct ImuParameters
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        // 左相机坐标系 C1 到 IMU/机体坐标系 B 的刚体变换：p_b = mTbc1 * p_c1
        Eigen::Matrix4d mTbc1 = Eigen::Matrix4d::Identity();

        double mNoiseGyro = 0.0;  // 陀螺仪白噪声密度（rad/s/sqrt(Hz)）
        double mNoiseAcc = 0.0;   // 加速度计白噪声密度（m/s^2/sqrt(Hz)）
        double mGyroWalk = 0.0;   // 陀螺仪偏置随机游走（rad/s^2/sqrt(Hz)）
        double mAccWalk = 0.0;    // 加速度计偏置随机游走（m/s^3/sqrt(Hz)）
        double mFrequency = 0.0;  // IMU 采样频率（Hz）
    };

    /**
     * @brief ORB 特征提取器参数。
     */
    struct OrbParameters
    {
        int mnFeatures = 1000;      // 每帧提取特征点上限（个）
        float mfScaleFactor = 1.2f; // 图像金字塔缩放因子（> 1.0）
        int mnLevels = 8;           // 金字塔层数（层）
        int mnIniThFast = 20;       // 初始 FAST 阈值（[0, 255]）
        int mnMinThFast = 7;        // 回退最小 FAST 阈值（[0, 255]）
    };

    /**
     * @brief 可视化器显示与初始视角参数。
     */
    struct ViewerParameters
    {
        float mfKeyFrameSize = 0.05f;      // 关键帧视锥深度（m）
        float mfKeyFrameLineWidth = 1.0f;  // 关键帧线宽（pixel）
        float mfGraphLineWidth = 0.9f;     // 共视图连线宽度（pixel）
        float mfPointSize = 2.0f;          // 地图点尺寸（pixel）
        float mfCameraSize = 0.08f;        // 当前相机视锥深度（m）
        float mfCameraLineWidth = 3.0f;    // 当前相机线宽（pixel）
        float mfViewpointX = 0.0f;         // 初始视点 X（m）
        float mfViewpointY = -0.7f;        // 初始视点 Y（m）
        float mfViewpointZ = -3.5f;        // 初始视点 Z（m）
        float mfViewpointF = 500.0f;       // 初始视点焦距（pixel）
    };

    /**
     * @brief 读取并校验 YAML 配置文件。
     * @param configFile YAML 配置文件路径。
     * @throws std::runtime_error 当文件无法打开、关键字段缺失或参数不合法时抛出。
     */
    explicit Settings(const std::string& configFile);

    /**
     * @brief 禁止拷贝构造，避免配置对象被意外复制。
     */
    Settings(const Settings&) = delete;

    /**
     * @brief 禁止拷贝赋值。
     */
    Settings& operator=(const Settings&) = delete;

    /**
     * @brief 获取左相机（Camera1）标定参数。
     * @return Camera1 标定结构体只读引用。
     */
    const CameraCalibration& GetCamera1() const noexcept { return mCamera1; }

    /**
     * @brief 获取右相机（Camera2）标定参数。
     * @return Camera2 标定结构体只读引用。
     */
    const CameraCalibration& GetCamera2() const noexcept { return mCamera2; }

    /**
     * @brief 判断是否配置了右相机。
     * @return 存在 Camera2 配置时返回 true。
     */
    bool HasCamera2() const noexcept { return mbHasCamera2; }

    /**
     * @brief 获取右相机 C2 到左相机 C1 的刚体变换：p_c1 = T_c1_c2 * p_c2。
     * @return 4x4 齐次变换矩阵只读引用。
     */
    const Eigen::Matrix4d& GetTc1c2() const noexcept { return mTc1c2; }

    /**
     * @brief 判断是否具备完整的双目配置（Camera2 与外参均存在）。
     * @return 具备双目配置时返回 true。
     */
    bool HasStereo() const noexcept { return mbHasCamera2 && mbHasStereoTransform; }

    /**
     * @brief 获取输入图像宽度（pixel）。
     * @return 图像宽度。
     */
    int GetWidth() const noexcept { return mnWidth; }

    /**
     * @brief 获取输入图像高度（pixel）。
     * @return 图像高度。
     */
    int GetHeight() const noexcept { return mnHeight; }

    /**
     * @brief 获取相机帧率（Hz）。
     * @return 帧率。
     */
    double GetFps() const noexcept { return mFps; }

    /**
     * @brief 获取彩色图像通道顺序标识（0: BGR，1: RGB）。
     * @return 通道顺序整数标识。
     */
    int GetRgb() const noexcept { return mnRgb; }

    /**
     * @brief 获取双目远近点深度阈值（基线倍数）。
     * @return 阈值数值。
     */
    double GetThDepth() const noexcept { return mThDepth; }

    /**
     * @brief 获取 IMU 参数结构体。
     * @return IMU 参数只读引用。
     */
    const ImuParameters& GetImu() const noexcept { return mImu; }

    /**
     * @brief 判断是否配置了 IMU 参数。
     * @return 存在 IMU 外参及噪声配置时返回 true。
     */
    bool HasImu() const noexcept { return mbHasImu; }

    /**
     * @brief 获取 ORB 特征提取参数。
     * @return ORB 参数只读引用。
     */
    const OrbParameters& GetOrb() const noexcept { return mOrb; }

    /**
     * @brief 获取可视化参数。
     * @return Viewer 参数只读引用。
     */
    const ViewerParameters& GetViewer() const noexcept { return mViewer; }

    /**
     * @brief 获取配置文件版本号。
     * @return 版本字符串只读引用。
     */
    const std::string& GetVersion() const noexcept { return msVersion; }

    /**
     * @brief 获取已加载的配置文件路径。
     * @return 文件路径只读引用。
     */
    const std::string& GetConfigFile() const noexcept { return msConfigFile; }

private:
    CameraCalibration mCamera1;
    CameraCalibration mCamera2;
    bool mbHasCamera2 = false;

    Eigen::Matrix4d mTc1c2 = Eigen::Matrix4d::Identity();
    bool mbHasStereoTransform = false;

    int mnWidth = 0;
    int mnHeight = 0;
    double mFps = 0.0;
    int mnRgb = 1;
    double mThDepth = 40.0;

    ImuParameters mImu;
    bool mbHasImu = false;

    OrbParameters mOrb;
    ViewerParameters mViewer;

    std::string msVersion;
    std::string msConfigFile;
};

#endif  // VIO_SETTINGS_H