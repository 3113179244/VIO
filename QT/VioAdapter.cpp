#include "VioAdapter.h"

#include <utility>

namespace vio_ui {

VioAdapter::VioAdapter(std::shared_ptr<VisualDataBridge> bridge)
    : m_bridge(std::move(bridge)) {}

void VioAdapter::PushFrame(const cv::Mat& annotatedImage,
                           const Eigen::Matrix4f& Twc,
                           TrackingState state,
                           double timestamp,
                           double fps,
                           double trackingTimeMs,
                           int matchedFeatures,
                           int extractedFeatures,
                           int totalKeyFrames,
                           int totalMapPoints,
                           const Eigen::Vector3f& velocity) {
    Telemetry tel;
    tel.timestamp = timestamp;
    tel.state = state;
    tel.fps = fps;
    tel.trackingTimeMs = trackingTimeMs;
    tel.totalKeyFrames = totalKeyFrames;
    tel.totalMapPoints = totalMapPoints;
    tel.matchedFeatures = matchedFeatures;
    tel.extractedFeatures = extractedFeatures;
    tel.currentTwc = Twc;
    tel.velocity = velocity;

    m_bridge->UpdateFrame(annotatedImage, tel, true, 0.01f);
}

void VioAdapter::PushMap(std::vector<MapPointData> mapPoints,
                         std::vector<KeyFrameData> keyFrames,
                         std::vector<Eigen::Vector3f> fullTrajectory) {
    m_bridge->UpdateMap(std::move(mapPoints), std::move(keyFrames));
    if (!fullTrajectory.empty()) {
        m_bridge->SetTrajectory(std::move(fullTrajectory));
    }
}

}  // namespace vio_ui