#ifndef SYSTEM_H
#define SYSTEM_H

#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <thread>
#include <iostream>
#include <mutex>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <opencv2/core/core.hpp>

#include "Tracking.h"
#include "FrameDrawer.h"
#include "Atlas.h"
#include "LocalMapping.h"
#include "LoopClosing.h"
#include "KeyFrameDatabase.h"
#include "ORBVocabulary.h"
#include "ImuTypes.h"
#include "Settings.h"

// 日志分级输出工具
class Verbose
{
public:
    enum eLevel
    {
        VERBOSITY_QUIET = 0,
        VERBOSITY_NORMAL = 1,
        VERBOSITY_VERBOSE = 2,
        VERBOSITY_VERY_VERBOSE = 3,
        VERBOSITY_DEBUG = 4
    };

    inline static eLevel th = VERBOSITY_NORMAL;

public:
    static void PrintMess(const std::string &str, eLevel lev)
    {
        if (lev <= th)
            std::cout << str << std::endl;
    }

    static void SetTh(eLevel _th)
    {
        th = _th;
    }
};

class FrameDrawer;
class Atlas;
class Map;
class MapPoint;
class KeyFrameDatabase;
class ORBVocabulary;
class Tracking;
class LocalMapping;
class LoopClosing;
class Settings;

// SLAM 系统总控类，对外提供追踪、状态查询与轨迹保存接口
class System
{
public:
    // 传感器模式
    enum eSensor
    {
        MONOCULAR = 0,
        STEREO = 1,
        RGBD = 2,
        IMU_MONOCULAR = 3,
        IMU_STEREO = 4,
        IMU_RGBD = 5,
    };

    // 地图文件序列化格式
    enum FileType
    {
        TEXT_FILE = 0,
        BINARY_FILE = 1,
    };

public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    System(const std::string &strVocFile,
           const std::string &strSettingsFile,
           const eSensor sensor,
           const int initFr = 0,
           const std::string &strSequence = std::string());

    ~System();

    System(const System &) = delete;
    System &operator=(const System &) = delete;

    // 追踪接口（返回世界到相机的位姿 Tcw）
    Sophus::SE3f TrackStereo(const cv::Mat &imLeft,
                             const cv::Mat &imRight,
                             const double &timestamp,
                             const std::vector<IMU::Point> &vImuMeas = std::vector<IMU::Point>(),
                             std::string filename = "");

    Sophus::SE3f TrackRGBD(const cv::Mat &im,
                           const cv::Mat &depthmap,
                           const double &timestamp,
                           const std::vector<IMU::Point> &vImuMeas = std::vector<IMU::Point>(),
                           std::string filename = "");

    Sophus::SE3f TrackMonocular(const cv::Mat &im,
                                const double &timestamp,
                                const std::vector<IMU::Point> &vImuMeas = std::vector<IMU::Point>(),
                                std::string filename = "");

    // 运行模式与生命周期控制
    void ActivateLocalizationMode();
    void DeactivateLocalizationMode();

    bool MapChanged();

    void Reset();
    void ResetActiveMap();

    void Shutdown();
    bool isShutDown();

    // 轨迹与调试数据导出
    void SaveTrajectoryTUM(const std::string &filename);
    void SaveKeyFrameTrajectoryTUM(const std::string &filename);

    void SaveTrajectoryEuRoC(const std::string &filename);
    void SaveKeyFrameTrajectoryEuRoC(const std::string &filename);

    void SaveTrajectoryEuRoC(const std::string &filename, Map *pMap);
    void SaveKeyFrameTrajectoryEuRoC(const std::string &filename, Map *pMap);

    void SaveDebugData(const int &iniIdx);

    void SaveTrajectoryKITTI(const std::string &filename);

    // 追踪状态与图像参数查询
    int GetTrackingState();
    std::vector<MapPoint *> GetTrackedMapPoints();
    std::vector<cv::KeyPoint> GetTrackedKeyPointsUn();

    double GetTimeFromIMUInit();
    bool isLost();
    bool isFinished();

    void ChangeDataset();

    float GetImageScale();

#ifdef REGISTER_TIMES
    void InsertRectTime(double &time);
    void InsertResizeTime(double &time);
    void InsertTrackTime(double &time);
#endif

private:
    // 地图持久化与校验
    void SaveAtlas(int type);
    bool LoadAtlas(int type);

    std::string CalculateCheckSum(std::string filename, int type);

    eSensor mSensor = IMU_MONOCULAR;

    // 核心子模块指针
    ORBVocabulary *mpVocabulary = nullptr;
    KeyFrameDatabase *mpKeyFrameDatabase = nullptr;
    Atlas *mpAtlas = nullptr;
    Tracking *mpTracker = nullptr;
    LocalMapping *mpLocalMapper = nullptr;
    LoopClosing *mpLoopCloser = nullptr;
    FrameDrawer *mpFrameDrawer = nullptr;

    // 后台建图与回环线程
    std::thread *mptLocalMapping = nullptr;
    std::thread *mptLoopClosing = nullptr;

    // 重置与模式切换同步标志
    std::mutex mMutexReset;
    bool mbReset = false;
    bool mbResetActiveMap = false;

    std::mutex mMutexMode;
    bool mbActivateLocalizationMode = false;
    bool mbDeactivateLocalizationMode = false;

    bool mbShutDown = false;

    // 最近一帧的追踪状态快照
    int mTrackingState = 0;
    std::vector<MapPoint *> mTrackedMapPoints;
    std::vector<cv::KeyPoint> mTrackedKeyPointsUn;
    std::mutex mMutexState;

    std::string mStrLoadAtlasFromFile;
    std::string mStrSaveAtlasToFile;
    std::string mStrVocabularyFilePath;

    Settings *settings_ = nullptr;
};

#endif // SYSTEM_H