#include "System.h"

#include "Settings.h"

#include <iostream>

System::System(const std::string& vocabularyFile,
               const std::string& settingsFile,
               Sensor sensor,
               int initFrame,
               const std::string& sequence)
    : mSensor(sensor),
      msVocabularyFilePath(vocabularyFile)
{
    (void)initFrame;
    (void)sequence;

    mpSettings = std::make_unique<Settings>(settingsFile);
    std::cout << "[INFO][System] [Stub] System initialized." << std::endl;
}

System::~System()
{
    Shutdown();
}

float System::GetImageScale() const
{
    // 桩实现默认不缩放输入图像
    return 1.0f;
}

Sophus::SE3f System::TrackMonocular(
    const cv::Mat& image,
    double timestamp,
    const std::vector<ImuType>& imuMeasurements,
    const std::string& filename)
{
    (void)timestamp;
    (void)imuMeasurements;
    (void)filename;

    if (image.empty())
    {
        std::cerr << "[ERROR][System] Input image is empty." << std::endl;
        return Sophus::SE3f();
    }

    // 桩实现暂返回单位位姿
    return Sophus::SE3f();
}

void System::Shutdown()
{
    // 原子交换保证多线程下关闭动作幂等
    if (mbShutDown.exchange(true))
        return;

    std::cout << "[INFO][System] [Stub] System shutdown." << std::endl;
}

bool System::IsShutDown() const
{
    return mbShutDown.load();
}

void System::SaveTrajectoryEuRoC(const std::string& filename)
{
    std::cout << "[INFO][System] [Stub] Skip saving trajectory to: " << filename << std::endl;
}

void System::SaveKeyFrameTrajectoryEuRoC(const std::string& filename)
{
    std::cout << "[INFO][System] [Stub] Skip saving keyframe trajectory to: "
              << filename << std::endl;
}