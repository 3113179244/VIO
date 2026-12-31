#pragma once

#include <memory>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "VisualDataBridge.h"

namespace vio_ui {

class VioAdapter {
public:
    explicit VioAdapter(std::shared_ptr<VisualDataBridge> bridge);

    // 由你的 Tracking / Viewer 线程直接调用
    void PushFrame(const cv::Mat& annotatedImage,
                   const Eigen::Matrix4f& Twc,
                   TrackingState state,
                   double timestamp,
                   double fps,
                   double trackingTimeMs,
                   int matchedFeatures,
                   int extractedFeatures,
                   int totalKeyFrames,
                   int totalMapPoints,
                   const Eigen::Vector3f& velocity = Eigen::Vector3f::Zero());

    // 由你的 MapDrawer / Atlas 线程按需调用（例如关键帧插入或回环矫正后）
    void PushMap(std::vector<MapPointData> mapPoints,
                 std::vector<KeyFrameData> keyFrames,
                 std::vector<Eigen::Vector3f> fullTrajectory = {});

private:
    std::shared_ptr<VisualDataBridge> m_bridge;
};

}  // namespace vio_ui