#include "System.h"

#include <iostream>

// 当前为桩实现（Stub），用于在未接入完整 SLAM 后端时联调编译与 UI 流程
System::System(const std::string &strVocFile,
               const std::string &strSettingsFile,
               const eSensor sensor,
               const int initFr,
               const std::string &strSequence)
    : mSensor(sensor),
      mStrVocabularyFilePath(strVocFile)
{
    (void)initFr;
    (void)strSequence;
    settings_ = new Settings(strSettingsFile);
    std::cout << "[Stub] System initialized." << std::endl;
}


System::~System()
{
    Shutdown();
    delete settings_;
    settings_ = nullptr;
}

// 桩实现默认不缩放输入图像
float System::GetImageScale()
{
    return 1.0f;
}

// 实现直接返回单位位姿
Sophus::SE3f System::TrackMonocular(const cv::Mat &im,
                                    const double &timestamp,
                                    const std::vector<IMUType> &vImuMeas,
                                    std::string filename)
{
    (void)im;
    (void)timestamp;
    (void)vImuMeas;
    (void)filename;
    return Sophus::SE3f();
}

// 幂等关闭，避免重复打印或重复释放
void System::Shutdown()
{
    if (mbShutDown)
        return;

    mbShutDown = true;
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