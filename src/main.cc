#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "System.h"
#include "ImuTypes.h"

#ifdef USE_QT_GUI
#include <QApplication>
#include <QSurfaceFormat>

#include "Viewer.h"
#include "ViewerAdapter.h"
#include "ViewerData.h"
#endif

// 去除字符串首尾的空白字符与双引号
static std::string Trim(const std::string &input)
{
    const std::size_t first = input.find_first_not_of(" \t\r\n\"");
    if (first == std::string::npos)
        return "";

    const std::size_t last = input.find_last_not_of(" \t\r\n\"");
    return input.substr(first, last - first + 1);
}

// 支持逗号分隔（CSV）和空白分隔两种行格式
static std::vector<std::string> SplitRow(const std::string &line)
{
    std::vector<std::string> fields;

    if (line.find(',') != std::string::npos)
    {
        std::string field;
        std::stringstream stream(line);
        while (std::getline(stream, field, ','))
            fields.push_back(Trim(field));
    }
    else
    {
        std::string field;
        std::stringstream stream(line);
        while (stream >> field)
            fields.push_back(Trim(field));
    }

    return fields;
}

// 判断是否为空行或以 '#' 开头的注释行
static bool IsCommentOrEmpty(const std::string &line)
{
    const std::string trimmed = Trim(line);
    return trimmed.empty() || trimmed[0] == '#';
}

// 检查文件名是否带有常见图像扩展名（忽略大小写）
static bool HasImageExtension(const std::string &filename)
{
    std::string ext = std::filesystem::path(filename).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext == ".png" || ext == ".jpg" || ext == ".jpeg";
}

// 读取 TUM-VI 相机 CSV，解析图像完整路径与秒级时间戳
static void LoadImagesTUMVI(const std::string &image_dir,
                            const std::string &camera_csv,
                            std::vector<std::string> &image_files,
                            std::vector<double> &camera_timestamps)
{
    std::ifstream file(camera_csv);
    if (!file.is_open())
        throw std::runtime_error("Cannot open camera CSV: " + camera_csv);

    const std::filesystem::path base_dir(image_dir);
    std::string line;
    while (std::getline(file, line))
    {
        if (IsCommentOrEmpty(line))
            continue;

        const std::vector<std::string> fields = SplitRow(line);
        if (fields.empty())
            continue;

        try
        {
            // TUM-VI 时间戳单位为纳秒，先用 long double 缩放以减少精度损失
            const double timestamp_s = static_cast<double>(std::stold(fields[0]) * 1e-9L);

            std::string filename = (fields.size() >= 2 && !fields[1].empty())
                                       ? fields[1]
                                       : (fields[0] + ".png");

            if (!HasImageExtension(filename))
                filename += ".png";

            const std::filesystem::path file_path(filename);
            const std::string full_path = file_path.is_absolute()
                                              ? file_path.string()
                                              : (base_dir / file_path).string();

            // 先完成全部解析，再成对写入，避免异常导致两个数组长度失步
            camera_timestamps.push_back(timestamp_s);
            image_files.push_back(full_path);
        }
        catch (const std::exception &)
        {
            continue;
        }
    }

    if (image_files.empty() || image_files.size() != camera_timestamps.size())
        throw std::runtime_error("No valid camera data found in: " + camera_csv);
}

// 读取 TUM-VI IMU CSV（列序：timestamp, gyro_x/y/z, acc_x/y/z）
static void LoadIMU(const std::string &imu_csv,
                    std::vector<double> &imu_timestamps,
                    std::vector<cv::Point3f> &accelerations,
                    std::vector<cv::Point3f> &gyroscopes)
{
    std::ifstream file(imu_csv);
    if (!file.is_open())
        throw std::runtime_error("Cannot open IMU CSV: " + imu_csv);

    std::string line;
    while (std::getline(file, line))
    {
        if (IsCommentOrEmpty(line))
            continue;

        const std::vector<std::string> fields = SplitRow(line);
        if (fields.size() < 7)
            continue;

        try
        {
            const double timestamp_s = static_cast<double>(std::stold(fields[0]) * 1e-9L);
            const float gyro_x = static_cast<float>(std::stod(fields[1]));
            const float gyro_y = static_cast<float>(std::stod(fields[2]));
            const float gyro_z = static_cast<float>(std::stod(fields[3]));
            const float acc_x = static_cast<float>(std::stod(fields[4]));
            const float acc_y = static_cast<float>(std::stod(fields[5]));
            const float acc_z = static_cast<float>(std::stod(fields[6]));

            imu_timestamps.push_back(timestamp_s);
            gyroscopes.emplace_back(gyro_x, gyro_y, gyro_z);
            accelerations.emplace_back(acc_x, acc_y, acc_z);
        }
        catch (const std::exception &)
        {
            continue;
        }
    }

    if (imu_timestamps.empty() ||
        imu_timestamps.size() != accelerations.size() ||
        imu_timestamps.size() != gyroscopes.size())
    {
        throw std::runtime_error("No valid IMU data found in: " + imu_csv);
    }
}

// GUI 线程与回放线程之间共享的控制状态
struct PlaybackControl
{
    std::atomic<bool> paused{false};
    std::atomic<bool> step_requested{false};
    std::atomic<bool> stop_requested{false};
    std::atomic<bool> restart_requested{false};
};

// 主回放循环：按时间戳读取图像与 IMU 数据并送入 SLAM 系统
static bool RunDatasetLoop(System &SLAM,
                           const std::vector<std::string> &image_files,
                           const std::vector<double> &camera_timestamps,
                           const std::vector<double> &imu_timestamps,
                           const std::vector<cv::Point3f> &accelerations,
                           const std::vector<cv::Point3f> &gyroscopes,
                           std::size_t initial_imu_index,
                           PlaybackControl *control
#ifdef USE_QT_GUI
                           ,
                           const std::shared_ptr<VioAdapter> &adapter,
                           const std::shared_ptr<VisualDataBridge> &bridge
#endif
)
{
    const float image_scale = SLAM.GetImageScale();
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    std::vector<double> tracking_times;
    tracking_times.reserve(image_files.size());

    bool ok = true;
    std::size_t imu_index = initial_imu_index;
    std::size_t image_index = 0;

    while (image_index < image_files.size() &&
           (!control || !control->stop_requested.load()))
    {

        if (control)
        {
            // 暂停期间轮询停止/重置与单步请求
            while (control->paused.load() &&
                   !control->stop_requested.load() &&
                   !control->restart_requested.load())
            {
                if (control->step_requested.exchange(false))
                    break;

                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }

            if (control->stop_requested.load())
                break;

            if (control->restart_requested.exchange(false))
            {
                // TODO: 在 System.cc 实现 System::Reset() 后，可在此调用 SLAM.Reset();
                image_index = 0;
                imu_index = initial_imu_index;
                tracking_times.clear();
                continue;
            }
        }

        cv::Mat image = cv::imread(image_files[image_index], cv::IMREAD_GRAYSCALE);
        if (image.empty())
        {
            std::cerr << "Failed to load image: " << image_files[image_index] << std::endl;
            ok = false;
            break;
        }

        // CLAHE 局部对比度增强
        cv::Mat enhanced;
        clahe->apply(image, enhanced);
        image = std::move(enhanced);

        const double frame_timestamp = camera_timestamps[image_index];

        // 收集上一帧之后至当前帧时刻之间的 IMU 测量
        std::vector<IMUType> imu_measurements;
        if (image_index > 0)
        {
            while (imu_index < imu_timestamps.size() &&
                   imu_timestamps[imu_index] <= frame_timestamp)
            {
                imu_measurements.emplace_back(
                    accelerations[imu_index].x,
                    accelerations[imu_index].y,
                    accelerations[imu_index].z,
                    gyroscopes[imu_index].x,
                    gyroscopes[imu_index].y,
                    gyroscopes[imu_index].z,
                    imu_timestamps[imu_index]);
                ++imu_index;
            }
        }

        if (image_scale > 0.0f && std::abs(image_scale - 1.0f) > 1e-6f)
        {
            const int width = static_cast<int>(image.cols * image_scale);
            const int height = static_cast<int>(image.rows * image_scale);
            if (width > 0 && height > 0)
                cv::resize(image, image, cv::Size(width, height));
        }

        const auto start = std::chrono::steady_clock::now();

        const Sophus::SE3f Tcw =
            SLAM.TrackMonocular(image, frame_timestamp, imu_measurements);

        const auto finish = std::chrono::steady_clock::now();
        const double tracking_time =
            std::chrono::duration_cast<std::chrono::duration<double>>(finish - start).count();
        tracking_times.push_back(tracking_time);

#ifdef USE_QT_GUI
        if (adapter)
        {
            const double tracking_time_ms = tracking_time * 1000.0;
            const double fps = (tracking_time > 1e-6) ? (1.0 / tracking_time) : 0.0;
            const Eigen::Matrix4f Twc = Tcw.inverse().matrix();

            // TODO: 在 System.cc 实现 GetTrackingState() / GetTrackedMapPoints() 后，
            //       替换下面的状态与特征/地图统计值，并按需调用 adapter->PushMap(...)
            adapter->PushFrame(
                image,
                Twc,
                TrackingState::NotInitialized,
                frame_timestamp,
                fps,
                tracking_time_ms,
                0,
                0,
                0,
                0);
        }
#else
        (void)Tcw;
#endif

        // 若处理快于帧间隔，休眠以模拟真实回放速度
        if (image_index + 1 < camera_timestamps.size() &&
            (!control || !control->stop_requested.load()))
        {
            const double frame_interval =
                camera_timestamps[image_index + 1] - frame_timestamp;
            if (frame_interval > 0.0 && tracking_time < frame_interval)
            {
                std::this_thread::sleep_for(
                    std::chrono::duration<double>(frame_interval - tracking_time));
            }
        }
        ++image_index;
    }

#ifdef USE_QT_GUI
    if (bridge && (!control || !control->stop_requested.load()))
    {
        bridge->SetStatusMessage(ok ? "Playback finished" : "Playback stopped on image error");
    }
#endif

    SLAM.Shutdown();
    SLAM.SaveTrajectoryEuRoC("CameraTrajectory.txt");
    SLAM.SaveKeyFrameTrajectoryEuRoC("KeyFrameTrajectory.txt");

    // 输出单帧追踪耗时统计（中位数与均值）
    if (!tracking_times.empty())
    {
        std::vector<double> sorted_times = tracking_times;
        std::sort(sorted_times.begin(), sorted_times.end());

        double total_time = 0.0;
        for (const double time : tracking_times)
            total_time += time;

        std::cout << "-------" << std::endl;
        std::cout << "Median tracking time: "
                  << sorted_times[sorted_times.size() / 2] << " s" << std::endl;
        std::cout << "Mean tracking time: "
                  << total_time / tracking_times.size() << " s" << std::endl;
    }

    return ok;
}

int main(int argc, char **argv)
{
    if (argc != 6)
    {
        std::cerr << "\nUsage: " << argv[0]
                  << " path_to_vocabulary"
                  << " path_to_settings"
                  << " path_to_image_folder"
                  << " path_to_camera_data.csv"
                  << " path_to_imu_data.csv"
                  << std::endl;
        return 1;
    }

    const std::string vocabulary_path = argv[1];
    const std::string settings_path = argv[2];
    const std::string image_dir = argv[3];
    const std::string camera_csv = argv[4];
    const std::string imu_csv = argv[5];

    std::vector<std::string> image_files;
    std::vector<double> camera_timestamps;
    std::vector<double> imu_timestamps;
    std::vector<cv::Point3f> accelerations;
    std::vector<cv::Point3f> gyroscopes;

    try
    {
        std::cout << "Loading TUM-VI camera data..." << std::endl;
        LoadImagesTUMVI(image_dir, camera_csv, image_files, camera_timestamps);

        std::cout << "Loading TUM-VI IMU data..." << std::endl;
        LoadIMU(imu_csv, imu_timestamps, accelerations, gyroscopes);
    }
    catch (const std::exception &e)
    {
        std::cerr << "Dataset loading failed: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "Camera frames: " << image_files.size() << std::endl;
    std::cout << "IMU measurements: " << imu_timestamps.size() << std::endl;

    // 定位到首帧相机时间戳之前最近的一条 IMU 记录
    std::size_t initial_imu_index = 0;
    while (initial_imu_index + 1 < imu_timestamps.size() &&
           imu_timestamps[initial_imu_index + 1] <= camera_timestamps.front())
    {
        ++initial_imu_index;
    }

    System SLAM(
        vocabulary_path,
        settings_path,
        System::IMU_MONOCULAR);

#ifdef USE_QT_GUI
#if QT_VERSION < QT_VERSION_CHECK(6, 0, 0)
    QApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
#endif

    // 必须在创建 QApplication 之前设置 OpenGL 3.3 Core Profile
    QSurfaceFormat format;
    format.setDepthBufferSize(24);
    format.setSamples(4);
    format.setVersion(3, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);

    auto bridge = std::make_shared<VisualDataBridge>();
    auto adapter = std::make_shared<VioAdapter>(bridge);
    PlaybackControl control;

    // 绑定界面控制按钮回调到线程安全状态
    ControlCallbacks callbacks;
    callbacks.onStart = [&]()
    {
        control.step_requested = false;
        control.paused = false;
    };
    callbacks.onPause = [&]()
    {
        control.paused = true;
        control.step_requested = false;
    };
    callbacks.onStep = [&]()
    {
        control.paused = true;
        control.step_requested = true;
    };
    callbacks.onReset = [&]()
    {
        control.step_requested = false;
        control.restart_requested = true;
        control.paused = false;
    };
    callbacks.onStop = [&]()
    {
        control.stop_requested = true;
        control.step_requested = false;
        control.paused = false;
    };
    bridge->SetCallbacks(callbacks);

    const Settings *settings = SLAM.GetSettings();
    if (!settings)
    {
        std::cerr << "[Main] System settings is null." << std::endl;
        return 1;
    }

    const auto &cam = settings->Camera1();
    const auto &viewer = settings->Viewer();

    CameraFrustumConfig frustumCfg;
    frustumCfg.fx = static_cast<float>(cam.fx);
    frustumCfg.fy = static_cast<float>(cam.fy);
    frustumCfg.cx = static_cast<float>(cam.cx);
    frustumCfg.cy = static_cast<float>(cam.cy);
    frustumCfg.width = settings->Width();
    frustumCfg.height = settings->Height();
    frustumCfg.keyFrameSize = viewer.keyFrameSize;
    frustumCfg.cameraSize = viewer.cameraSize;

    if (!frustumCfg.IsValid())
    {
        std::cerr << "[Main] Invalid camera frustum config from settings file: "
                  << settings->ConfigFile() << std::endl;
        return 1;
    }

    MainWindow window(bridge, frustumCfg);
    window.show();

    // 数据回放在工作线程运行，避免阻塞 Qt 主事件循环
    std::atomic<bool> loop_ok{true};
    std::thread worker([&]()
                       { loop_ok = RunDatasetLoop(
                             SLAM,
                             image_files,
                             camera_timestamps,
                             imu_timestamps,
                             accelerations,
                             gyroscopes,
                             initial_imu_index,
                             &control,
                             adapter,
                             bridge); });

    const int ret = app.exec();
    control.stop_requested = true;
    control.paused = false;
    if (worker.joinable())
        worker.join();

    return (ret != 0) ? ret : (loop_ok.load() ? 0 : 1);
#else
    const bool loop_ok = RunDatasetLoop(
        SLAM,
        image_files,
        camera_timestamps,
        imu_timestamps,
        accelerations,
        gyroscopes,
        initial_imu_index,
        nullptr);

    return loop_ok ? 0 : 1;
#endif
}