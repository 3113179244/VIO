#ifndef VIO_VIEWERDATA_H
#define VIO_VIEWERDATA_H

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

/**
 * @brief 跟踪状态枚举（后续实现 include/Tracking.h 时建议直接复用或统一定义源）。
 */
enum class TrackingState : int
{
    SystemNotReady = -1,
    NoImagesYet    = 0,
    NotInitialized = 1,
    OK             = 2,
    RecentlyLost   = 3,
    Lost           = 4,
    OKKlt          = 5
};

/**
 * @brief 将跟踪状态枚举转换为用于界面展示的字符串标签。
 * @param state 跟踪状态枚举值。
 * @return 静态常量 UTF-8 字符串指针。
 */
inline const char* TrackingStateToString(TrackingState state)
{
    switch (state)
    {
        case TrackingState::SystemNotReady: return "SYSTEM NOT READY";
        case TrackingState::NoImagesYet:    return "NO IMAGES YET";
        case TrackingState::NotInitialized: return "NOT INITIALIZED";
        case TrackingState::OK:             return "TRACKING OK";
        case TrackingState::RecentlyLost:   return "RECENTLY LOST";
        case TrackingState::Lost:           return "LOST";
        case TrackingState::OKKlt:          return "TRACKING OK (KLT)";
        default:                            return "UNKNOWN";
    }
}

/**
 * @brief 可视化三维地图点快照数据（世界坐标系 W）。
 */
struct MapPointData
{
    Eigen::Vector3f mPos = Eigen::Vector3f::Zero();  // 地图点在世界系 W 下的坐标（m）
    bool mbIsReference = false;                      // 是否为局部/参考地图点（高亮显示）
};

/**
 * @brief 可视化关键帧位姿快照数据。
 */
struct KeyFrameData
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    std::uint64_t mnId = 0;                          // 关键帧唯一 ID
    Eigen::Matrix4f mTwc = Eigen::Matrix4f::Identity();  // 相机到世界的刚体变换，列向量右乘：p_w = Twc * p_c（平移单位：m）
    bool mbIsCurrentMap = true;                      // 是否属于当前活跃子地图
};

/**
 * @brief 相机视锥绘制所需的内参与尺寸配置。
 */
struct CameraFrustumConfig
{
    float mfFx = 0.0f;            // x 方向焦距（pixel）
    float mfFy = 0.0f;            // y 方向焦距（pixel）
    float mfCx = 0.0f;            // 主点 x 坐标（pixel）
    float mfCy = 0.0f;            // 主点 y 坐标（pixel）
    int mnWidth = 0;              // 图像宽度（pixel）
    int mnHeight = 0;             // 图像高度（pixel）
    float mfKeyFrameSize = 0.0f;  // 关键帧视锥深度（m）
    float mfCameraSize = 0.0f;    // 当前相机视锥深度（m）

    /**
     * @brief 校验内参、分辨率和视锥尺寸是否均为合法有限正值。
     * @return 参数全部有效时返回 true，否则返回 false。
     */
    bool IsValid() const
    {
        return std::isfinite(mfFx) && std::isfinite(mfFy) &&
               std::isfinite(mfCx) && std::isfinite(mfCy) &&
               std::isfinite(mfKeyFrameSize) && std::isfinite(mfCameraSize) &&
               mfFx > 0.0f && mfFy > 0.0f &&
               mnWidth > 0 && mnHeight > 0 &&
               mfKeyFrameSize > 0.0f && mfCameraSize > 0.0f;
    }
};

/**
 * @brief 单帧系统状态与位姿遥测数据。
 */
struct Telemetry
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    double mTimestamp = 0.0;                         // 帧时间戳（s）
    TrackingState mState = TrackingState::NotInitialized;  // 当前跟踪状态
    double mFps = 0.0;                               // 瞬时跟踪帧率（Hz）
    double mTrackingTimeMs = 0.0;                    // 单帧跟踪耗时（ms）
    int mnTotalKeyFrames = 0;                        // 关键帧总数（个）
    int mnTotalMapPoints = 0;                        // 地图点总数（个）
    int mnMatchedFeatures = 0;                       // 当前帧匹配特征数（个）
    int mnExtractedFeatures = 0;                     // 当前帧提取特征总数（个）
    Eigen::Matrix4f mCurrentTwc = Eigen::Matrix4f::Identity();  // 相机到世界位姿，列向量右乘：p_w = Twc * p_c（平移单位：m）
    Eigen::Vector3f mVelocity = Eigen::Vector3f::Zero();        // 世界系 W 下的速度向量（m/s）
    std::string msStatusMessage;                     // 可选状态栏提示文本
};

/**
 * @brief 供 UI 线程消费的不可变帧/地图快照与分项脏标记。
 */
struct VisualSnapshot
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Telemetry mTelemetry;                                         // 最新遥测数据副本
    std::shared_ptr<const cv::Mat> mpFrameImage;                  // 最新图像（共享不可变引用，避免锁内深拷贝）
    std::shared_ptr<const std::vector<MapPointData>> mpMapPoints; // 最新地图点集合（共享不可变引用）
    std::shared_ptr<const std::vector<KeyFrameData>> mpKeyFrames; // 最新关键帧集合（共享不可变引用）
    std::vector<Eigen::Vector3f> mvTrajectory;                    // 最新世界系 W 轨迹点序列（m）

    bool mbTelemetryChanged = false;
    bool mbFrameChanged = false;
    bool mbMapChanged = false;
    bool mbTrajectoryChanged = false;
    bool mbPoseChanged = false;
};

/**
 * @brief Qt 界面向后台回放/SLAM 线程发送控制指令的回调集合。
 */
struct ControlCallbacks
{
    std::function<void()> mOnStart;  // 启动/继续回调
    std::function<void()> mOnPause;  // 暂停回调
    std::function<void()> mOnReset;  // 重置回调
    std::function<void()> mOnStop;   // 停止/关闭回调
    std::function<void()> mOnStep;   // 单步执行回调
};

/**
 * @brief 线程安全的可视化数据桥接器，用于隔离算法/回放线程与 Qt UI 线程。
 *
 * 并发规则：
 * - mMutex 保护遥测、图像指针、地图/关键帧指针、轨迹双端队列、重置代际及各脏标记；
 * - mCbMutex 独立保护控制回调集合；两把锁从不嵌套持有，避免死锁；
 * - 图像克隆与地图容器包装均在锁外完成，锁内仅交换智能指针与轻量状态。
 */
class VisualDataBridge
{
public:
    static constexpr std::size_t kMaxTrajectoryPoints = 50000;

    /**
     * @brief 默认构造函数，初始化空可视化状态。
     */
    VisualDataBridge() = default;

    /**
     * @brief 默认析构函数。
     */
    ~VisualDataBridge() = default;

    /**
     * @brief 获取当前重置代际计数，供后台线程提交帧/地图前做过期帧校验。
     * @return 单调递增的重置代际号。
     */
    std::uint64_t GetResetEpoch() const
    {
        std::lock_guard<std::mutex> lock(mMutex);
        return mnResetEpoch;
    }

    /**
     * @brief 提交最新图像与遥测数据，并可选按步长自动追加世界系轨迹点。
     * @param frame 当前帧图像（函数将在锁外深拷贝，允许为空矩阵）。
     * @param telemetry 当前帧遥测信息（其中 mCurrentTwc 满足 p_w = Twc * p_c，平移单位：m）。
     * @param autoAppendTrajectory 为 true 且跟踪正常时自动追加轨迹点。
     * @param minTrajStep 相邻轨迹点最小欧氏距离阈值（m），要求有限且 >= 0。
     * @param expectedEpoch 可选代际号；与当前 mnResetEpoch 不一致时丢弃该过期帧。
     * @return 数据成功写入时返回 true；因代际过期被丢弃时返回 false。
     */
    bool UpdateFrame(const cv::Mat& frame,
                     const Telemetry& telemetry,
                     bool autoAppendTrajectory = true,
                     float minTrajStep = 0.01f,
                     std::optional<std::uint64_t> expectedEpoch = std::nullopt)
    {
        // 在锁外完成图像深拷贝，缩短持锁时间
        std::shared_ptr<const cv::Mat> frameCopy;
        if (!frame.empty())
        {
            frameCopy = std::make_shared<cv::Mat>(frame.clone());
        }

        std::lock_guard<std::mutex> lock(mMutex);
        if (expectedEpoch.has_value() && *expectedEpoch != mnResetEpoch)
        {
            return false;
        }

        mTelemetry = telemetry;
        mbTelemetryDirty = true;
        mbPoseDirty = true;

        if (frameCopy)
        {
            mpFrameImage = std::move(frameCopy);
            mbFrameDirty = true;
        }

        const bool isTrackingOk =
            (telemetry.mState == TrackingState::OK ||
             telemetry.mState == TrackingState::OKKlt);

        if (autoAppendTrajectory &&
            isTrackingOk &&
            std::isfinite(minTrajStep) &&
            minTrajStep >= 0.0f &&
            telemetry.mCurrentTwc.allFinite())
        {
            const Eigen::Vector3f t = telemetry.mCurrentTwc.block<3, 1>(0, 3);
            if (mdqTrajectory.empty() ||
                (t - mdqTrajectory.back()).norm() >= minTrajStep)
            {
                if (mdqTrajectory.size() >= kMaxTrajectoryPoints)
                {
                    mdqTrajectory.pop_front();
                }
                mdqTrajectory.push_back(t);
                mbTrajectoryDirty = true;
            }
        }

        return true;
    }

    /**
     * @brief 更新三维地图点与关键帧快照。
     * @param mapPoints 地图点列表（按移动语义接管所有权，锁外包装为不可变容器）。
     * @param keyFrames 关键帧列表（按移动语义接管所有权，锁外包装为不可变容器）。
     * @param expectedEpoch 可选代际号；与当前 mnResetEpoch 不一致时丢弃更新。
     * @return 数据成功写入时返回 true；因代际过期被丢弃时返回 false。
     */
    bool UpdateMap(std::vector<MapPointData> mapPoints,
                   std::vector<KeyFrameData> keyFrames,
                   std::optional<std::uint64_t> expectedEpoch = std::nullopt)
    {
        std::shared_ptr<const std::vector<MapPointData>> pointsPtr;
        if (!mapPoints.empty())
        {
            pointsPtr = std::make_shared<std::vector<MapPointData>>(std::move(mapPoints));
        }

        std::shared_ptr<const std::vector<KeyFrameData>> keyFramesPtr;
        if (!keyFrames.empty())
        {
            keyFramesPtr = std::make_shared<std::vector<KeyFrameData>>(std::move(keyFrames));
        }

        std::lock_guard<std::mutex> lock(mMutex);
        if (expectedEpoch.has_value() && *expectedEpoch != mnResetEpoch)
        {
            return false;
        }

        mpMapPoints = std::move(pointsPtr);
        mpKeyFrames = std::move(keyFramesPtr);
        mbMapDirty = true;
        return true;
    }

    /**
     * @brief 全量替换当前世界系 W 下的轨迹点序列（自动过滤非有限值并限制上限）。
     * @param trajectory 新轨迹点列表（m）。
     * @param expectedEpoch 可选代际号；与当前 mnResetEpoch 不一致时丢弃更新。
     * @return 数据成功写入时返回 true；因代际过期被丢弃时返回 false。
     */
    bool SetTrajectory(std::vector<Eigen::Vector3f> trajectory,
                       std::optional<std::uint64_t> expectedEpoch = std::nullopt)
    {
        std::deque<Eigen::Vector3f> bounded = BuildBoundedTrajectory(trajectory);

        std::lock_guard<std::mutex> lock(mMutex);
        if (expectedEpoch.has_value() && *expectedEpoch != mnResetEpoch)
        {
            return false;
        }

        mdqTrajectory = std::move(bounded);
        mbTrajectoryDirty = true;
        return true;
    }

    /**
     * @brief 在单次加锁内原子更新地图点、关键帧与可选完整轨迹，避免跨线程快照撕裂。
     * @param mapPoints 地图点列表（按移动语义接管所有权）。
     * @param keyFrames 关键帧列表（按移动语义接管所有权）。
     * @param fullTrajectory 可选完整轨迹点列表（m）；为空时不覆盖既有轨迹。
     * @param expectedEpoch 可选代际号；与当前 mnResetEpoch 不一致时丢弃更新。
     * @return 数据成功写入时返回 true；因代际过期被丢弃时返回 false。
     */
    bool UpdateMapAndTrajectory(std::vector<MapPointData> mapPoints,
                                std::vector<KeyFrameData> keyFrames,
                                std::vector<Eigen::Vector3f> fullTrajectory,
                                std::optional<std::uint64_t> expectedEpoch = std::nullopt)
    {
        std::shared_ptr<const std::vector<MapPointData>> pointsPtr;
        if (!mapPoints.empty())
        {
            pointsPtr = std::make_shared<std::vector<MapPointData>>(std::move(mapPoints));
        }

        std::shared_ptr<const std::vector<KeyFrameData>> keyFramesPtr;
        if (!keyFrames.empty())
        {
            keyFramesPtr = std::make_shared<std::vector<KeyFrameData>>(std::move(keyFrames));
        }

        const bool hasTrajectory = !fullTrajectory.empty();
        std::deque<Eigen::Vector3f> boundedTrajectory;
        if (hasTrajectory)
        {
            boundedTrajectory = BuildBoundedTrajectory(fullTrajectory);
        }

        std::lock_guard<std::mutex> lock(mMutex);
        if (expectedEpoch.has_value() && *expectedEpoch != mnResetEpoch)
        {
            return false;
        }

        mpMapPoints = std::move(pointsPtr);
        mpKeyFrames = std::move(keyFramesPtr);
        mbMapDirty = true;

        if (hasTrajectory)
        {
            mdqTrajectory = std::move(boundedTrajectory);
            mbTrajectoryDirty = true;
        }

        return true;
    }

    /**
     * @brief 设置状态栏提示文本并标记遥测脏位。
     * @param message 待显示的状态栏 UTF-8 文本。
     */
    void SetStatusMessage(const std::string& message)
    {
        std::lock_guard<std::mutex> lock(mMutex);
        mTelemetry.msStatusMessage = message;
        mbTelemetryDirty = true;
    }

    /**
     * @brief 清空所有缓冲数据并递增重置代际号，阻止旧代际异步帧回写。
     */
    void Clear()
    {
        std::lock_guard<std::mutex> lock(mMutex);
        ++mnResetEpoch;
        mTelemetry = Telemetry{};
        mpFrameImage.reset();
        mpMapPoints.reset();
        mpKeyFrames.reset();
        mdqTrajectory.clear();

        mbTelemetryDirty = true;
        mbFrameDirty = true;
        mbMapDirty = true;
        mbTrajectoryDirty = true;
        mbPoseDirty = true;
    }

    /**
     * @brief 拉取自上次消费以来发生变化的增量可视化快照。
     * @param out 输出快照结构体（mvTrajectory 会复用已有容量以减少频繁分配）。
     * @return 若至少有一类数据发生变化返回 true；无任何更新时返回 false。
     */
    bool PullSnapshot(VisualSnapshot& out)
    {
        std::lock_guard<std::mutex> lock(mMutex);

        out.mbTelemetryChanged = false;
        out.mbFrameChanged = false;
        out.mbMapChanged = false;
        out.mbTrajectoryChanged = false;
        out.mbPoseChanged = false;

        if (!mbTelemetryDirty &&
            !mbFrameDirty &&
            !mbMapDirty &&
            !mbTrajectoryDirty &&
            !mbPoseDirty)
        {
            return false;
        }

        if (mbTelemetryDirty || mbPoseDirty)
        {
            out.mTelemetry = mTelemetry;
        }

        if (mbTelemetryDirty)
        {
            out.mbTelemetryChanged = true;
            mbTelemetryDirty = false;
        }

        if (mbPoseDirty)
        {
            out.mbPoseChanged = true;
            mbPoseDirty = false;
        }

        if (mbFrameDirty)
        {
            out.mpFrameImage = mpFrameImage;
            out.mbFrameChanged = true;
            mbFrameDirty = false;
        }

        if (mbMapDirty)
        {
            out.mpMapPoints = mpMapPoints;
            out.mpKeyFrames = mpKeyFrames;
            out.mbMapChanged = true;
            mbMapDirty = false;
        }

        if (mbTrajectoryDirty)
        {
            // 仅在轨迹新增或替换时拷贝，且复用 out.mvTrajectory 已分配内存
            out.mvTrajectory.assign(mdqTrajectory.begin(), mdqTrajectory.end());
            out.mbTrajectoryChanged = true;
            mbTrajectoryDirty = false;
        }

        return true;
    }

    /**
     * @brief 注册或清空界面控制回调函数集合。
     * @param callbacks 新回调集合（按移动语义存储）。
     */
    void SetCallbacks(ControlCallbacks callbacks)
    {
        std::lock_guard<std::mutex> lock(mCbMutex);
        mCallbacks = std::move(callbacks);
    }

    /**
     * @brief 获取当前控制回调函数集合的线程安全副本。
     * @return ControlCallbacks 副本。
     */
    ControlCallbacks GetCallbacks() const
    {
        std::lock_guard<std::mutex> lock(mCbMutex);
        return mCallbacks;
    }

private:
    /**
     * @brief 过滤非有限轨迹点并将长度截断至最近 kMaxTrajectoryPoints 个点。
     * @param trajectory 原始世界系轨迹点列表（m）。
     * @return 有界且全部有限的双端队列。
     */
    static std::deque<Eigen::Vector3f> BuildBoundedTrajectory(
        const std::vector<Eigen::Vector3f>& trajectory)
    {
        std::deque<Eigen::Vector3f> bounded;
        for (const Eigen::Vector3f& point : trajectory)
        {
            if (!point.allFinite())
            {
                continue;
            }
            if (bounded.size() >= kMaxTrajectoryPoints)
            {
                bounded.pop_front();
            }
            bounded.push_back(point);
        }
        return bounded;
    }

    mutable std::mutex mMutex;
    std::uint64_t mnResetEpoch = 0;
    Telemetry mTelemetry;
    std::shared_ptr<const cv::Mat> mpFrameImage;
    std::shared_ptr<const std::vector<MapPointData>> mpMapPoints;
    std::shared_ptr<const std::vector<KeyFrameData>> mpKeyFrames;
    std::deque<Eigen::Vector3f> mdqTrajectory;

    bool mbTelemetryDirty = false;
    bool mbFrameDirty = false;
    bool mbMapDirty = false;
    bool mbTrajectoryDirty = false;
    bool mbPoseDirty = false;

    mutable std::mutex mCbMutex;
    ControlCallbacks mCallbacks;
};

#endif  // VIO_VIEWERDATA_H