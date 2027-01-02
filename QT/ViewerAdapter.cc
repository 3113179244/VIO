#include "ViewerAdapter.h"

#include <iostream>
#include <utility>

static constexpr float kDefaultMinTrajectoryStep = 0.01f;

ViewerAdapter::ViewerAdapter(std::shared_ptr<VisualDataBridge> bridge)
    : mpBridge(std::move(bridge))
{
    if (!mpBridge)
    {
        std::cerr << "[ERROR][ViewerAdapter] VisualDataBridge pointer is null."
                  << std::endl;
    }
}

bool ViewerAdapter::PushFrame(const cv::Mat& annotatedImage,
                              const Eigen::Matrix4f& Twc,
                              TrackingState state,
                              double timestamp,
                              double fps,
                              double trackingTimeMs,
                              int matchedFeatures,
                              int extractedFeatures,
                              int totalKeyFrames,
                              int totalMapPoints,
                              const Eigen::Vector3f& velocity,
                              std::optional<std::uint64_t> expectedEpoch)
{
    if (!mpBridge)
    {
        std::cerr << "[ERROR][ViewerAdapter] Cannot push frame: bridge is null."
                  << std::endl;
        return false;
    }

    Telemetry telemetry;
    telemetry.mTimestamp = timestamp;
    telemetry.mState = state;
    telemetry.mFps = fps;
    telemetry.mTrackingTimeMs = trackingTimeMs;
    telemetry.mnTotalKeyFrames = totalKeyFrames;
    telemetry.mnTotalMapPoints = totalMapPoints;
    telemetry.mnMatchedFeatures = matchedFeatures;
    telemetry.mnExtractedFeatures = extractedFeatures;
    telemetry.mCurrentTwc = Twc;
    telemetry.mVelocity = velocity;

    return mpBridge->UpdateFrame(
        annotatedImage,
        telemetry,
        true,
        kDefaultMinTrajectoryStep,
        expectedEpoch);
}

bool ViewerAdapter::PushMap(std::vector<MapPointData> mapPoints,
                            std::vector<KeyFrameData> keyFrames,
                            std::vector<Eigen::Vector3f> fullTrajectory,
                            std::optional<std::uint64_t> expectedEpoch)
{
    if (!mpBridge)
    {
        std::cerr << "[ERROR][ViewerAdapter] Cannot push map: bridge is null."
                  << std::endl;
        return false;
    }

    // 单锁原子提交地图、关键帧与轨迹，防止 UI 拉取到跨锁撕裂快照
    return mpBridge->UpdateMapAndTrajectory(
        std::move(mapPoints),
        std::move(keyFrames),
        std::move(fullTrajectory),
        expectedEpoch);
}