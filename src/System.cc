#include "System.h"

#include <iostream>

System::System(const std::string &strVocFile,
               const std::string &strSettingsFile,
               const eSensor sensor,
               bool bUseViewer)
{
    (void)strVocFile;
    (void)strSettingsFile;
    (void)sensor;
    (void)bUseViewer;
    std::cout << "[Stub] System initialized." << std::endl;
}

float System::GetImageScale() const
{
    // 返回 1.0f 避免 main.cc 中 cv::resize 收到 0 尺寸
    return 1.0f;
}

void System::TrackMonocular(const cv::Mat &im,
                            double timestamp,
                            const std::vector<IMU::Point> &vImuMeas)
{
    (void)im;
    (void)timestamp;
    (void)vImuMeas;
}

void System::Shutdown()
{
    std::cout << "[Stub] System shutdown." << std::endl;
}

void System::SaveTrajectoryEuRoC(const std::string &filename)
{
    std::cout << "[Stub] Skip saving trajectory to: " << filename << std::endl;
}

void System::SaveKeyFrameTrajectoryEuRoC(const std::string &filename)
{
    std::cout << "[Stub] Skip saving keyframe trajectory to: " << filename << std::endl;
}