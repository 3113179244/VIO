#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <utility>
#include <vector>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <Eigen/Core>
#include <opencv2/core.hpp>

enum class TrackingState : int {
    SystemNotReady = -1,
    NoImagesYet    = 0,
    NotInitialized = 1,
    OK             = 2,
    RecentlyLost   = 3,
    Lost           = 4,
    OKKlt          = 5
};

inline const char* TrackingStateToString(TrackingState state) {
    switch (state) {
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

struct MapPointData {
    Eigen::Vector3f pos = Eigen::Vector3f::Zero();
    bool isReference = false;  // 局部/参考地图点（高亮显示）
};

struct KeyFrameData {
    uint64_t id = 0;
    Eigen::Matrix4f Twc = Eigen::Matrix4f::Identity();
    bool isCurrentMap = true;
};

struct CameraFrustumConfig {
    float fx = 0.0f;
    float fy = 0.0f;
    float cx = 0.0f;
    float cy = 0.0f;
    int width = 0;
    int height = 0;
    float keyFrameSize = 0.0f;
    float cameraSize = 0.0f;

    bool IsValid() const {
        return std::isfinite(fx) && std::isfinite(fy) &&
               std::isfinite(cx) && std::isfinite(cy) &&
               std::isfinite(keyFrameSize) && std::isfinite(cameraSize) &&
               fx > 0.0f && fy > 0.0f &&
               width > 0 && height > 0 &&
               keyFrameSize > 0.0f && cameraSize > 0.0f;
    }
};

struct Telemetry {
    double timestamp = 0.0;
    TrackingState state = TrackingState::NotInitialized;
    double fps = 0.0;
    double trackingTimeMs = 0.0;
    int totalKeyFrames = 0;
    int totalMapPoints = 0;
    int matchedFeatures = 0;
    int extractedFeatures = 0;
    Eigen::Matrix4f currentTwc = Eigen::Matrix4f::Identity();
    Eigen::Vector3f velocity = Eigen::Vector3f::Zero();
    std::string statusMessage;
};

struct VisualSnapshot {
    Telemetry telemetry;
    cv::Mat frameImage;
    std::vector<MapPointData> mapPoints;
    std::vector<KeyFrameData> keyFrames;
    std::vector<Eigen::Vector3f> trajectory;
    bool frameChanged = false;
    bool mapChanged = false;
};

struct ControlCallbacks {
    std::function<void()> onStart;
    std::function<void()> onPause;
    std::function<void()> onReset;
    std::function<void()> onStop;
    std::function<void()> onStep;
};

class VisualDataBridge {
public:
    static constexpr size_t kMaxTrajectoryPoints = 50000;

    void UpdateFrame(const cv::Mat& frame,
                     const Telemetry& telemetry,
                     bool autoAppendTrajectory = true,
                     float minTrajStep = 0.01f) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_telemetry = telemetry;

        if (!frame.empty()) {
            m_frameImage = frame.clone();
            m_frameDirty = true;
        }

        if (autoAppendTrajectory &&
            (telemetry.state == TrackingState::OK ||
             telemetry.state == TrackingState::OKKlt)) {
            const Eigen::Vector3f t = telemetry.currentTwc.block<3, 1>(0, 3);
            if (m_trajectory.empty() ||
                (t - m_trajectory.back()).norm() >= minTrajStep) {
                if (m_trajectory.size() >= kMaxTrajectoryPoints) {
                    m_trajectory.erase(m_trajectory.begin());
                }
                m_trajectory.push_back(t);
                m_mapDirty = true;
            }
        }
    }

    void UpdateMap(std::vector<MapPointData> mapPoints,
                   std::vector<KeyFrameData> keyFrames) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_mapPoints = std::move(mapPoints);
        m_keyFrames = std::move(keyFrames);
        m_mapDirty = true;
    }

    void SetTrajectory(std::vector<Eigen::Vector3f> trajectory) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_trajectory = std::move(trajectory);
        m_mapDirty = true;
    }

    void SetStatusMessage(const std::string& msg) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_telemetry.statusMessage = msg;
    }

    void Clear() {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_telemetry = Telemetry{};
        m_frameImage.release();
        m_mapPoints.clear();
        m_keyFrames.clear();
        m_trajectory.clear();
        m_frameDirty = true;
        m_mapDirty = true;
    }

    void PullSnapshot(VisualSnapshot& out) {
        std::lock_guard<std::mutex> lock(m_mutex);
        out.telemetry = m_telemetry;

        if (m_frameDirty) {
            out.frameImage = m_frameImage.empty() ? cv::Mat() : m_frameImage.clone();
            out.frameChanged = true;
            m_frameDirty = false;
        } else {
            out.frameChanged = false;
        }

        if (m_mapDirty) {
            out.mapPoints = m_mapPoints;
            out.keyFrames = m_keyFrames;
            out.trajectory = m_trajectory;
            out.mapChanged = true;
            m_mapDirty = false;
        } else {
            out.mapChanged = false;
        }
    }

    void SetCallbacks(ControlCallbacks callbacks) {
        std::lock_guard<std::mutex> lock(m_cbMutex);
        m_callbacks = std::move(callbacks);
    }

    ControlCallbacks GetCallbacks() const {
        std::lock_guard<std::mutex> lock(m_cbMutex);
        return m_callbacks;
    }

private:
    mutable std::mutex m_mutex;
    Telemetry m_telemetry;
    cv::Mat m_frameImage;
    std::vector<MapPointData> m_mapPoints;
    std::vector<KeyFrameData> m_keyFrames;
    std::vector<Eigen::Vector3f> m_trajectory;
    bool m_frameDirty = false;
    bool m_mapDirty = false;

    mutable std::mutex m_cbMutex;
    ControlCallbacks m_callbacks;
};
