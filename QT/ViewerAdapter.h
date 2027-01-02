#ifndef VIO_VIEWERADAPTER_H
#define VIO_VIEWERADAPTER_H

#include "ViewerData.h"

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

/**
 * @brief 算法/回放线程到 VisualDataBridge 的线程安全数据提交适配器。
 */
class ViewerAdapter
{
public:
    /**
     * @brief 构造适配器并持有数据桥接器共享指针。
     * @param bridge 可视化数据桥接器实例（应非空）。
     */
    explicit ViewerAdapter(std::shared_ptr<VisualDataBridge> bridge);

    /**
     * @brief 默认析构函数。
     */
    ~ViewerAdapter() = default;

    /**
     * @brief 提交单帧跟踪图像、位姿与状态统计（可由 Tracking/回放线程直接调用）。
     * @param annotatedImage 当前帧图像（允许为空矩阵）。
     * @param Twc 相机到世界的刚体变换矩阵，列向量右乘：p_w = Twc * p_c（平移单位：m）。
     * @param state 当前跟踪状态枚举。
     * @param timestamp 当前帧时间戳（s）。
     * @param fps 瞬时跟踪帧率（Hz）。
     * @param trackingTimeMs 单帧跟踪耗时（ms）。
     * @param matchedFeatures 匹配特征数（个）。
     * @param extractedFeatures 提取特征总数（个）。
     * @param totalKeyFrames 当前关键帧总数（个）。
     * @param totalMapPoints 当前地图点总数（个）。
     * @param velocity 世界系 W 下的速度向量（m/s）。
     * @param expectedEpoch 可选重置代际号，用于丢弃重置前尚未结束的异步旧帧。
     * @return 成功提交返回 true；桥接器为空或代际过期返回 false。
     */
    bool PushFrame(const cv::Mat& annotatedImage,
                   const Eigen::Matrix4f& Twc,
                   TrackingState state,
                   double timestamp,
                   double fps,
                   double trackingTimeMs,
                   int matchedFeatures,
                   int extractedFeatures,
                   int totalKeyFrames,
                   int totalMapPoints,
                   const Eigen::Vector3f& velocity = Eigen::Vector3f::Zero(),
                   std::optional<std::uint64_t> expectedEpoch = std::nullopt);

    /**
     * @brief 原子提交地图点、关键帧与可选完整轨迹（可由建图/回环矫正线程按需调用）。
     * @param mapPoints 地图点列表（按移动语义接管所有权，世界系 W，单位：m）。
     * @param keyFrames 关键帧列表（按移动语义接管所有权，满足 p_w = Twc * p_c）。
     * @param fullTrajectory 可选完整轨迹点列表（m）；为空时保留既有轨迹。
     * @param expectedEpoch 可选重置代际号，用于丢弃重置前的异步更新。
     * @return 成功提交返回 true；桥接器为空或代际过期返回 false。
     */
    bool PushMap(std::vector<MapPointData> mapPoints,
                 std::vector<KeyFrameData> keyFrames,
                 std::vector<Eigen::Vector3f> fullTrajectory = {},
                 std::optional<std::uint64_t> expectedEpoch = std::nullopt);

private:
    std::shared_ptr<VisualDataBridge> mpBridge;
};

#endif  // VIO_VIEWERADAPTER_H