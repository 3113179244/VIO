#ifndef VIO_SYSTEM_H
#define VIO_SYSTEM_H

#include "ImuTypes.h"

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <sophus/se3.hpp>

#include <atomic>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

class FrameDrawer;
class KeyFrameDatabase;
class LocalMapping;
class LoopClosing;
class Map;
class MapPoint;
class ORBVocabulary;
class Settings;
class Tracking;

/**
 * @brief 线程安全的日志分级输出工具。
 */
class Verbose
{
public:
    /**
     * @brief 日志过滤等级，数值越大输出越详细。
     */
    enum class Level
    {
        Quiet = 0,
        Normal = 1,
        Verbose = 2,
        VeryVerbose = 3,
        Debug = 4
    };

    /**
     * @brief 当 level 不高于当前阈值时输出日志消息。
     * @param message 待输出日志文本（建议遵循 "[LEVEL][Module] message" 格式）。
     * @param level 该条日志的等级。
     */
    static void PrintMessage(const std::string& message, Level level)
    {
        if (static_cast<int>(level) <= static_cast<int>(mThreshold.load()))
        {
            std::lock_guard<std::mutex> lock(mLogMutex);
            std::cout << message << std::endl;
        }
    }

    /**
     * @brief 设置全局日志过滤阈值。
     * @param threshold 目标日志等级。
     */
    static void SetThreshold(Level threshold)
    {
        mThreshold.store(threshold);
    }

    /**
     * @brief 获取当前日志过滤阈值。
     * @return 当前日志等级。
     */
    static Level GetThreshold()
    {
        return mThreshold.load();
    }

private:
    inline static std::atomic<Level> mThreshold{Level::Normal};
    inline static std::mutex mLogMutex;
};

/**
 * @brief SLAM/VIO 系统总控类，对外提供初始化、跟踪、状态查询与轨迹导出接口。
 */
class System
{
public:
    /**
     * @brief 支持的传感器运行模式。
     */
    enum class Sensor
    {
        Monocular = 0,
        Stereo = 1,
        RGBD = 2,
        ImuMonocular = 3,
        ImuStereo = 4,
        ImuRGBD = 5
    };

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * @brief 构造并初始化系统配置与子模块。
     * @param vocabularyFile ORB 词袋文件路径。
     * @param settingsFile YAML 配置文件路径。
     * @param sensor 传感器模式枚举。
     * @param initFrame 起始帧索引（默认 0）。
     * @param sequence 数据序列名称（可选）。
     * @throws std::runtime_error 当配置文件加载或校验失败时抛出。
     */
    System(const std::string& vocabularyFile,
           const std::string& settingsFile,
           Sensor sensor,
           int initFrame = 0,
           const std::string& sequence = std::string());

    /**
     * @brief 析构系统并确保安全关闭后台线程与释放资源。
     */
    ~System();

    /**
     * @brief 禁止拷贝构造。
     */
    System(const System&) = delete;

    /**
     * @brief 禁止拷贝赋值。
     */
    System& operator=(const System&) = delete;

    /**
     * @brief 处理双目（可选融合 IMU）帧并返回世界到左相机的位姿 Tcw。
     * @param imLeft 左目图像。
     * @param imRight 右目图像。
     * @param timestamp 图像时间戳（s）。
     * @param imuMeasurements 上一帧至当前帧之间的 IMU 测量序列。
     * @param filename 可选帧文件名标识。
     * @return 变换矩阵 Tcw（p_c = Tcw * p_w）。
     */
    Sophus::SE3f TrackStereo(
        const cv::Mat& imLeft,
        const cv::Mat& imRight,
        double timestamp,
        const std::vector<ImuType>& imuMeasurements = std::vector<ImuType>(),
        const std::string& filename = "");

    /**
     * @brief 处理 RGB-D（可选融合 IMU）帧并返回世界到相机的位姿 Tcw。
     * @param image 彩色或灰度图像。
     * @param depthMap 深度图。
     * @param timestamp 图像时间戳（s）。
     * @param imuMeasurements 上一帧至当前帧之间的 IMU 测量序列。
     * @param filename 可选帧文件名标识。
     * @return 变换矩阵 Tcw（p_c = Tcw * p_w）。
     */
    Sophus::SE3f TrackRGBD(
        const cv::Mat& image,
        const cv::Mat& depthMap,
        double timestamp,
        const std::vector<ImuType>& imuMeasurements = std::vector<ImuType>(),
        const std::string& filename = "");

    /**
     * @brief 处理单目（可选融合 IMU）帧并返回世界到相机的位姿 Tcw。
     * @param image 输入灰度或彩色图像。
     * @param timestamp 图像时间戳（s）。
     * @param imuMeasurements 上一帧至当前帧之间的 IMU 测量序列。
     * @param filename 可选帧文件名标识。
     * @return 变换矩阵 Tcw（p_c = Tcw * p_w）；输入无效时返回单位位姿并记录错误日志。
     */
    Sophus::SE3f TrackMonocular(
        const cv::Mat& image,
        double timestamp,
        const std::vector<ImuType>& imuMeasurements = std::vector<ImuType>(),
        const std::string& filename = "");

    /**
     * @brief 请求切换为纯定位模式（暂停局部建图）。
     */
    void ActivateLocalizationMode();

    /**
     * @brief 请求退出纯定位模式并恢复建图。
     */
    void DeactivateLocalizationMode();

    /**
     * @brief 查询地图自上次检查后是否发生重大更新（例如回环矫正或重置）。
     * @return 地图已变更时返回 true。
     */
    bool MapChanged() const;

    /**
     * @brief 请求重置当前系统状态与地图。
     */
    void Reset();

    /**
     * @brief 幂等关闭系统并等待后台线程安全退出。
     */
    void Shutdown();

    /**
     * @brief 查询系统是否已执行关闭操作。
     * @return 已关闭时返回 true。
     */
    bool IsShutDown() const;

    /**
     * @brief 按 TUM 格式保存完整相机轨迹。
     * @param filename 输出文件路径。
     */
    void SaveTrajectoryTUM(const std::string& filename);

    /**
     * @brief 按 TUM 格式保存关键帧轨迹。
     * @param filename 输出文件路径。
     */
    void SaveKeyFrameTrajectoryTUM(const std::string& filename);

    /**
     * @brief 按 EuRoC 格式保存完整轨迹。
     * @param filename 输出文件路径。
     */
    void SaveTrajectoryEuRoC(const std::string& filename);

    /**
     * @brief 按 EuRoC 格式保存关键帧轨迹。
     * @param filename 输出文件路径。
     */
    void SaveKeyFrameTrajectoryEuRoC(const std::string& filename);

    /**
     * @brief 按指定起始索引保存调试数据。
     * @param initialIndex 调试数据起始帧索引。
     */
    void SaveDebugData(int initialIndex);

    /**
     * @brief 按 KITTI 格式保存完整相机轨迹。
     * @param filename 输出文件路径。
     */
    void SaveTrajectoryKITTI(const std::string& filename);

    /**
     * @brief 获取最近一帧的跟踪状态码。
     * @return 跟踪状态整数值。
     */
    int GetTrackingState() const;

    /**
     * @brief 获取最近一帧关联的地图点指针列表。
     * @return 地图点指针向量副本。
     */
    std::vector<MapPoint*> GetTrackedMapPoints() const;

    /**
     * @brief 获取最近一帧的去畸变特征点列表。
     * @return 特征点向量副本。
     */
    std::vector<cv::KeyPoint> GetTrackedKeyPointsUn() const;

    /**
     * @brief 获取自 IMU 初始化完成以来经过的时间。
     * @return 时间间隔（s）。
     */
    double GetTimeFromImuInit() const;

    /**
     * @brief 判断跟踪线程当前是否处于丢失状态。
     * @return 丢失时返回 true。
     */
    bool IsLost() const;

    /**
     * @brief 判断系统流程是否已结束。
     * @return 已结束时返回 true。
     */
    bool IsFinished() const;

    /**
     * @brief 获取输入图像预处理缩放因子。
     * @return 缩放比例（> 0）。
     */
    float GetImageScale() const;

    /**
     * @brief 获取只读配置对象指针。
     * @return Settings 指针（由 System 独占管理，调用方不负责释放）。
     */
    const Settings* GetSettings() const { return mpSettings.get(); }

private:
    Sensor mSensor = Sensor::ImuMonocular;

    // 暂未实现的占位子模块指针；待对应头文件补齐类定义后统一迁移为 std::unique_ptr
    ORBVocabulary* mpVocabulary = nullptr;
    KeyFrameDatabase* mpKeyFrameDatabase = nullptr;
    Map* mpMap = nullptr;
    Tracking* mpTracker = nullptr;
    LocalMapping* mpLocalMapper = nullptr;
    LoopClosing* mpLoopCloser = nullptr;
    FrameDrawer* mpFrameDrawer = nullptr;

    // 后台线程与配置对象（由 System 独占持有）
    std::unique_ptr<std::thread> mpLocalMappingThread;
    std::unique_ptr<std::thread> mpLoopClosingThread;
    std::unique_ptr<Settings> mpSettings;

    // 重置与模式切换同步标志
    mutable std::mutex mMutexReset;
    bool mbReset = false;

    mutable std::mutex mMutexMode;
    bool mbActivateLocalizationMode = false;
    bool mbDeactivateLocalizationMode = false;

    std::atomic<bool> mbShutDown{false};

    // 最近一帧跟踪状态快照
    mutable std::mutex mMutexState;
    int mnTrackingState = 0;
    std::vector<MapPoint*> mvTrackedMapPoints;
    std::vector<cv::KeyPoint> mvTrackedKeyPointsUn;

    std::string msVocabularyFilePath;
};

#endif  // VIO_SYSTEM_H