#include "ImuTypes.h"
#include "Settings.h"
#include "System.h"

#ifdef USE_QT_GUI
#include "Viewer.h"
#include "ViewerAdapter.h"
#include "ViewerData.h"
#endif

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#ifdef USE_QT_GUI
#include <QApplication>
#include <QSurfaceFormat>
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

constexpr double kClaheClipLimit = 3.0;
constexpr int kClaheTileSize = 8;
constexpr int kPausePollIntervalMs = 20;
constexpr long double kNanosecondsToSeconds = 1e-9L;
constexpr double kSecondsToMilliseconds = 1000.0;
constexpr float kMinImageScaleDiff = 1e-6f;
constexpr double kMinTrackingTimeSec = 1e-6;
constexpr std::size_t kMaxLoggedRowWarnings = 10;

/**
 * @brief 去除字符串首尾的空白字符及双引号。
 * @param input 原始输入字符串。
 * @return 清理后的字符串。
 */
static std::string Trim(const std::string& input)
{
    const std::size_t first = input.find_first_not_of(" \t\r\n\"");
    if (first == std::string::npos)
        return "";

    const std::size_t last = input.find_last_not_of(" \t\r\n\"");
    return input.substr(first, last - first + 1);
}

/**
 * @brief 将单行文本按逗号（CSV）或空白符切分为字段列表。
 * @param line 输入行文本。
 * @return 经过首尾清理的字段列表。
 */
static std::vector<std::string> SplitRow(const std::string& line)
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

/**
 * @brief 判断文本行是否为空行或以 '#' 开头的注释行。
 * @param line 输入行文本。
 * @return 空行或注释行返回 true。
 */
static bool IsCommentOrEmpty(const std::string& line)
{
    const std::string trimmed = Trim(line);
    return trimmed.empty() || trimmed[0] == '#';
}

/**
 * @brief 判断首个字段是否为以字母开头的表头名称。
 * @param firstField 当前行首字段。
 * @return 以英文字母开头时返回 true。
 */
static bool IsHeaderLine(const std::string& firstField)
{
    if (firstField.empty())
        return false;

    const unsigned char firstChar = static_cast<unsigned char>(firstField[0]);
    return std::isalpha(firstChar) != 0;
}

/**
 * @brief 严格解析纳秒时间戳并转换为秒级 double 时间戳。
 * @param text 待解析的纳秒时间戳文本。
 * @param outTimestampSec 输出转换后的秒级时间戳（s）。
 * @return 解析成功、无尾随非法字符且非负有限时返回 true。
 */
static bool ParseTimestampNsToSec(const std::string& text, double& outTimestampSec)
{
    if (text.empty())
        return false;

    std::size_t parsedLength = 0;
    const long double timestampNs = std::stold(text, &parsedLength);
    if (parsedLength != text.size() || !std::isfinite(timestampNs) || timestampNs < 0.0L)
        return false;

    // 先用 long double 缩放再降为 double，降低纳秒级大整数的精度损失
    const double timestampSec = static_cast<double>(timestampNs * kNanosecondsToSeconds);
    if (!std::isfinite(timestampSec))
        return false;

    outTimestampSec = timestampSec;
    return true;
}

/**
 * @brief 严格解析单个有限浮点数。
 * @param text 待解析文本。
 * @param outValue 输出解析结果。
 * @return 完整匹配且数值有限时返回 true。
 */
static bool ParseDoubleStrict(const std::string& text, double& outValue)
{
    if (text.empty())
        return false;

    std::size_t parsedLength = 0;
    const double value = std::stod(text, &parsedLength);
    if (parsedLength != text.size() || !std::isfinite(value))
        return false;

    outValue = value;
    return true;
}

/**
 * @brief 检查文件名是否带有受支持的图像扩展名（忽略大小写）。
 * @param filename 文件名或路径字符串。
 * @return 为 .png/.jpg/.jpeg 时返回 true。
 */
static bool HasImageExtension(const std::string& filename)
{
    std::string ext = std::filesystem::path(filename).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return ext == ".png" || ext == ".jpg" || ext == ".jpeg";
}

/**
 * @brief 读取 TUM-VI 相机 CSV 文件，解析图像路径与秒级时间戳。
 * @param imageDir 图像文件夹路径。
 * @param cameraCsv 相机 CSV 文件路径。
 * @param imageFiles 输出图像完整路径列表。
 * @param cameraTimestamps 输出递增的秒级时间戳列表（s）。
 * @throws std::runtime_error 当文件无法打开或无任何有效记录时抛出。
 */
static void LoadImagesTumVi(const std::string& imageDir,
                            const std::string& cameraCsv,
                            std::vector<std::string>& imageFiles,
                            std::vector<double>& cameraTimestamps)
{
    std::ifstream file(cameraCsv);
    if (!file.is_open())
        throw std::runtime_error("[ERROR][Dataset] Cannot open camera CSV: " + cameraCsv);

    const std::filesystem::path baseDir(imageDir);
    std::string line;
    std::size_t lineNumber = 0;
    std::size_t skippedRows = 0;
    bool isFirstDataLine = true;

    while (std::getline(file, line))
    {
        ++lineNumber;
        if (IsCommentOrEmpty(line))
            continue;

        const std::vector<std::string> fields = SplitRow(line);
        if (fields.empty())
            continue;

        if (isFirstDataLine)
        {
            isFirstDataLine = false;
            if (IsHeaderLine(fields[0]))
            {
                std::cout << "[INFO][Dataset] Skipping camera CSV header at line "
                          << lineNumber << "." << std::endl;
                continue;
            }
        }

        try
        {
            double timestampSec = 0.0;
            if (!ParseTimestampNsToSec(fields[0], timestampSec))
                throw std::invalid_argument("invalid timestamp");

            if (!cameraTimestamps.empty() && timestampSec <= cameraTimestamps.back())
                throw std::invalid_argument("non-monotonic timestamp");

            std::string filename = (fields.size() >= 2 && !fields[1].empty())
                                       ? fields[1]
                                       : (fields[0] + ".png");
            if (!HasImageExtension(filename))
                filename += ".png";

            const std::filesystem::path filePath(filename);
            const std::string fullPath = filePath.is_absolute()
                                             ? filePath.string()
                                             : (baseDir / filePath).string();

            // 先完成全部校验，再成对写入以保持数组长度一致
            cameraTimestamps.push_back(timestampSec);
            imageFiles.push_back(fullPath);
        }
        catch (const std::exception& e)
        {
            ++skippedRows;
            if (skippedRows <= kMaxLoggedRowWarnings)
            {
                std::cerr << "[WARN][Dataset] Skipping invalid camera row at line "
                          << lineNumber << ": " << e.what() << std::endl;
            }
        }
    }

    if (skippedRows > 0)
    {
        std::cerr << "[WARN][Dataset] Total skipped camera rows in "
                  << cameraCsv << ": " << skippedRows << std::endl;
    }

    if (imageFiles.empty() || imageFiles.size() != cameraTimestamps.size())
    {
        throw std::runtime_error(
            "[ERROR][Dataset] No valid camera records found in: " + cameraCsv);
    }
}

/**
 * @brief 读取 TUM-VI IMU CSV 文件（列序：timestamp[ns], gyro_xyz[rad/s], acc_xyz[m/s^2]）。
 * @param imuCsv IMU CSV 文件路径。
 * @param imuTimestamps 输出递增的秒级时间戳列表（s）。
 * @param accelerations 输出线加速度列表（m/s^2）。
 * @param gyroscopes 输出角速度列表（rad/s）。
 * @throws std::runtime_error 当文件无法打开或无任何有效记录时抛出。
 */
static void LoadImu(const std::string& imuCsv,
                    std::vector<double>& imuTimestamps,
                    std::vector<cv::Point3f>& accelerations,
                    std::vector<cv::Point3f>& gyroscopes)
{
    std::ifstream file(imuCsv);
    if (!file.is_open())
        throw std::runtime_error("[ERROR][Dataset] Cannot open IMU CSV: " + imuCsv);

    std::string line;
    std::size_t lineNumber = 0;
    std::size_t skippedRows = 0;
    bool isFirstDataLine = true;

    while (std::getline(file, line))
    {
        ++lineNumber;
        if (IsCommentOrEmpty(line))
            continue;

        const std::vector<std::string> fields = SplitRow(line);
        if (fields.size() < 7)
        {
            if (isFirstDataLine && !fields.empty() && IsHeaderLine(fields[0]))
            {
                isFirstDataLine = false;
                std::cout << "[INFO][Dataset] Skipping IMU CSV header at line "
                          << lineNumber << "." << std::endl;
                continue;
            }

            isFirstDataLine = false;
            ++skippedRows;
            if (skippedRows <= kMaxLoggedRowWarnings)
            {
                std::cerr << "[WARN][Dataset] Skipping IMU row with fewer than 7 columns at line "
                          << lineNumber << "." << std::endl;
            }
            continue;
        }

        if (isFirstDataLine)
        {
            isFirstDataLine = false;
            if (IsHeaderLine(fields[0]))
            {
                std::cout << "[INFO][Dataset] Skipping IMU CSV header at line "
                          << lineNumber << "." << std::endl;
                continue;
            }
        }

        try
        {
            double timestampSec = 0.0;
            double gyroX = 0.0;
            double gyroY = 0.0;
            double gyroZ = 0.0;
            double accX = 0.0;
            double accY = 0.0;
            double accZ = 0.0;

            if (!ParseTimestampNsToSec(fields[0], timestampSec) ||
                !ParseDoubleStrict(fields[1], gyroX) ||
                !ParseDoubleStrict(fields[2], gyroY) ||
                !ParseDoubleStrict(fields[3], gyroZ) ||
                !ParseDoubleStrict(fields[4], accX) ||
                !ParseDoubleStrict(fields[5], accY) ||
                !ParseDoubleStrict(fields[6], accZ))
            {
                throw std::invalid_argument("invalid numeric value");
            }

            if (!imuTimestamps.empty() && timestampSec <= imuTimestamps.back())
                throw std::invalid_argument("non-monotonic timestamp");

            imuTimestamps.push_back(timestampSec);
            gyroscopes.emplace_back(
                static_cast<float>(gyroX),
                static_cast<float>(gyroY),
                static_cast<float>(gyroZ));
            accelerations.emplace_back(
                static_cast<float>(accX),
                static_cast<float>(accY),
                static_cast<float>(accZ));
        }
        catch (const std::exception& e)
        {
            ++skippedRows;
            if (skippedRows <= kMaxLoggedRowWarnings)
            {
                std::cerr << "[WARN][Dataset] Skipping invalid IMU row at line "
                          << lineNumber << ": " << e.what() << std::endl;
            }
        }
    }

    if (skippedRows > 0)
    {
        std::cerr << "[WARN][Dataset] Total skipped IMU rows in "
                  << imuCsv << ": " << skippedRows << std::endl;
    }

    if (imuTimestamps.empty() ||
        imuTimestamps.size() != accelerations.size() ||
        imuTimestamps.size() != gyroscopes.size())
    {
        throw std::runtime_error(
            "[ERROR][Dataset] No valid IMU records found in: " + imuCsv);
    }
}

/**
 * @brief GUI 线程与回放工作线程共享的原子播放控制状态。
 */
struct PlaybackControl
{
    std::atomic<bool> mbPaused{false};
    std::atomic<bool> mbStepRequested{false};
    std::atomic<bool> mbStopRequested{false};
    std::atomic<bool> mbRestartRequested{false};
};

/**
 * @brief 执行数据集主回放循环，按时间戳读取图像与 IMU 测量并送入 SLAM 系统。
 * @param slam 已初始化的系统实例引用。
 * @param imageFiles 图像文件路径列表。
 * @param cameraTimestamps 图像时间戳列表（s）。
 * @param imuTimestamps IMU 时间戳列表（s）。
 * @param accelerations IMU 加速度列表（m/s^2）。
 * @param gyroscopes IMU 角速度列表（rad/s）。
 * @param initialImuIndex 首帧相机时刻前最近一条 IMU 索引（供首帧预积分锚点使用）。
 * @param control 播放控制状态指针（无 GUI 模式时为 nullptr）。
 * @return 回放过程无图像读取错误时返回 true，否则返回 false。
 */
static bool RunDatasetLoop(System& slam,
                           const std::vector<std::string>& imageFiles,
                           const std::vector<double>& cameraTimestamps,
                           const std::vector<double>& imuTimestamps,
                           const std::vector<cv::Point3f>& accelerations,
                           const std::vector<cv::Point3f>& gyroscopes,
                           std::size_t initialImuIndex,
                           PlaybackControl* control
#ifdef USE_QT_GUI
                           ,
                           const std::shared_ptr<ViewerAdapter>& adapter,
                           const std::shared_ptr<VisualDataBridge>& bridge
#endif
)
{
    const float imageScale = slam.GetImageScale();
    const bool useImageScale =
        imageScale > 0.0f && std::abs(imageScale - 1.0f) > kMinImageScaleDiff;

    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(
        kClaheClipLimit, cv::Size(kClaheTileSize, kClaheTileSize));

    std::vector<double> trackingTimes;
    trackingTimes.reserve(imageFiles.size());

    bool isOk = true;
    std::size_t imuIndex = initialImuIndex;
    std::size_t imageIndex = 0;

    while (imageIndex < imageFiles.size() &&
           (!control || !control->mbStopRequested.load()))
    {
        if (control)
        {
            while (control->mbPaused.load() &&
                   !control->mbStopRequested.load() &&
                   !control->mbRestartRequested.load())
            {
                if (control->mbStepRequested.exchange(false))
                    break;

                std::this_thread::sleep_for(
                    std::chrono::milliseconds(kPausePollIntervalMs));
            }

            if (control->mbStopRequested.load())
                break;

            if (control->mbRestartRequested.exchange(false))
            {
                // TODO: 在 System.cc 实现 System::Reset() 后，在此调用 slam.Reset();
                imageIndex = 0;
                imuIndex = initialImuIndex;
                trackingTimes.clear();
                continue;
            }
        }

#ifdef USE_QT_GUI
        const std::uint64_t frameEpoch = bridge ? bridge->GetResetEpoch() : 0;
#endif

        cv::Mat image = cv::imread(imageFiles[imageIndex], cv::IMREAD_GRAYSCALE);
        if (image.empty())
        {
            std::cerr << "[ERROR][Main] Failed to load image: "
                      << imageFiles[imageIndex] << std::endl;
            isOk = false;
            break;
        }

        // 局部直方图均衡化以增强弱纹理区域特征
        cv::Mat enhanced;
        clahe->apply(image, enhanced);
        image = std::move(enhanced);

        const double frameTimestamp = cameraTimestamps[imageIndex];

        // 收集上一帧后至当前帧时刻的 IMU 测量；第 0 帧保留 initialImuIndex 作为起始锚点
        std::vector<ImuType> imuMeasurements;
        if (imageIndex > 0)
        {
            while (imuIndex < imuTimestamps.size() &&
                   imuTimestamps[imuIndex] <= frameTimestamp)
            {
                imuMeasurements.emplace_back(
                    accelerations[imuIndex].x,
                    accelerations[imuIndex].y,
                    accelerations[imuIndex].z,
                    gyroscopes[imuIndex].x,
                    gyroscopes[imuIndex].y,
                    gyroscopes[imuIndex].z,
                    imuTimestamps[imuIndex]);
                ++imuIndex;
            }
        }

        if (useImageScale)
        {
            const int scaledWidth = static_cast<int>(std::lround(image.cols * imageScale));
            const int scaledHeight = static_cast<int>(std::lround(image.rows * imageScale));
            if (scaledWidth > 0 && scaledHeight > 0)
                cv::resize(image, image, cv::Size(scaledWidth, scaledHeight));
        }

        const auto startTime = std::chrono::steady_clock::now();
        const Sophus::SE3f Tcw = slam.TrackMonocular(image, frameTimestamp, imuMeasurements);
        const auto finishTime = std::chrono::steady_clock::now();

        const double trackingTimeSec =
            std::chrono::duration_cast<std::chrono::duration<double>>(finishTime - startTime).count();
        trackingTimes.push_back(trackingTimeSec);

#ifdef USE_QT_GUI
        if (adapter)
        {
            const double trackingTimeMs = trackingTimeSec * kSecondsToMilliseconds;
            const double fps =
                (trackingTimeSec > kMinTrackingTimeSec) ? (1.0 / trackingTimeSec) : 0.0;
            const Eigen::Matrix4f Twc = Tcw.inverse().matrix();

            // TODO: 在 System.cc 实现 GetTrackingState()/GetTrackedMapPoints() 后替换为真实统计量
            adapter->PushFrame(
                image,
                Twc,
                TrackingState::NotInitialized,
                frameTimestamp,
                fps,
                trackingTimeMs,
                0,
                0,
                0,
                0,
                Eigen::Vector3f::Zero(),
                bridge ? std::optional<std::uint64_t>(frameEpoch) : std::nullopt);
        }
#else
        (void)Tcw;
#endif

        // 若单帧耗时低于帧间隔，休眠以接近真实回放节拍
        if (imageIndex + 1 < cameraTimestamps.size() &&
            (!control || !control->mbStopRequested.load()))
        {
            const double frameInterval = cameraTimestamps[imageIndex + 1] - frameTimestamp;
            if (frameInterval > 0.0 && trackingTimeSec < frameInterval)
            {
                std::this_thread::sleep_for(
                    std::chrono::duration<double>(frameInterval - trackingTimeSec));
            }
        }
        ++imageIndex;
    }

#ifdef USE_QT_GUI
    if (bridge && (!control || !control->mbStopRequested.load()))
    {
        bridge->SetStatusMessage(
            isOk ? "Playback finished" : "Playback stopped on image error");
    }
#endif

    slam.Shutdown();
    slam.SaveTrajectoryEuRoC("CameraTrajectory.txt");
    slam.SaveKeyFrameTrajectoryEuRoC("KeyFrameTrajectory.txt");

    if (!trackingTimes.empty())
    {
        std::vector<double> sortedTimes = trackingTimes;
        std::sort(sortedTimes.begin(), sortedTimes.end());

        double totalTime = 0.0;
        for (double durationSec : trackingTimes)
            totalTime += durationSec;

        std::cout << "[INFO][Main] Median tracking time: "
                  << sortedTimes[sortedTimes.size() / 2] << " s" << std::endl;
        std::cout << "[INFO][Main] Mean tracking time: "
                  << totalTime / static_cast<double>(trackingTimes.size()) << " s" << std::endl;
    }

    return isOk;
}

/**
 * @brief 程序入口：解析命令行参数、加载 TUM-VI 数据并启动回放与可选 Qt 可视化界面。
 * @param argc 命令行参数数量（固定为 6）。
 * @param argv 依次为：可执行文件、词袋路径、配置文件路径、图像目录、相机 CSV、IMU CSV。
 * @return 正常完成返回 0，否则返回非零错误码。
 */
int main(int argc, char** argv)
{
    if (argc != 6)
    {
        std::cerr << "[ERROR][Main] Usage: " << argv[0]
                  << " path_to_vocabulary"
                  << " path_to_settings"
                  << " path_to_image_folder"
                  << " path_to_camera_data.csv"
                  << " path_to_imu_data.csv" << std::endl;
        return 1;
    }

    const std::string vocabularyPath = argv[1];
    const std::string settingsPath = argv[2];
    const std::string imageDir = argv[3];
    const std::string cameraCsv = argv[4];
    const std::string imuCsv = argv[5];

    std::vector<std::string> imageFiles;
    std::vector<double> cameraTimestamps;
    std::vector<double> imuTimestamps;
    std::vector<cv::Point3f> accelerations;
    std::vector<cv::Point3f> gyroscopes;

    try
    {
        std::cout << "[INFO][Main] Loading TUM-VI camera data..." << std::endl;
        LoadImagesTumVi(imageDir, cameraCsv, imageFiles, cameraTimestamps);

        std::cout << "[INFO][Main] Loading TUM-VI IMU data..." << std::endl;
        LoadImu(imuCsv, imuTimestamps, accelerations, gyroscopes);
    }
    catch (const std::exception& e)
    {
        std::cerr << "[ERROR][Main] Dataset loading failed: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "[INFO][Main] Camera frames: " << imageFiles.size() << std::endl;
    std::cout << "[INFO][Main] IMU measurements: " << imuTimestamps.size() << std::endl;

    // 定位到首帧相机时间戳之前或同时刻的最近一条 IMU 记录作为起始锚点
    std::size_t initialImuIndex = 0;
    while (initialImuIndex + 1 < imuTimestamps.size() &&
           imuTimestamps[initialImuIndex + 1] <= cameraTimestamps.front())
    {
        ++initialImuIndex;
    }

    std::unique_ptr<System> slam;
    try
    {
        slam = std::make_unique<System>(
            vocabularyPath,
            settingsPath,
            System::Sensor::ImuMonocular);
    }
    catch (const std::exception& e)
    {
        std::cerr << "[ERROR][Main] System initialization failed: " << e.what() << std::endl;
        return 1;
    }

#ifdef USE_QT_GUI
    const Settings* settings = slam->GetSettings();
    if (!settings)
    {
        std::cerr << "[ERROR][Main] System settings pointer is null." << std::endl;
        return 1;
    }

    const Settings::CameraCalibration& cam = settings->GetCamera1();
    const Settings::ViewerParameters& viewer = settings->GetViewer();
    const float imageScale = slam->GetImageScale();
    const float frustumScale =
        (imageScale > 0.0f && std::abs(imageScale - 1.0f) > kMinImageScaleDiff)
            ? imageScale
            : 1.0f;

    CameraFrustumConfig frustumConfig;
    frustumConfig.mfFx = static_cast<float>(cam.mFx) * frustumScale;
    frustumConfig.mfFy = static_cast<float>(cam.mFy) * frustumScale;
    frustumConfig.mfCx = static_cast<float>(cam.mCx) * frustumScale;
    frustumConfig.mfCy = static_cast<float>(cam.mCy) * frustumScale;
    frustumConfig.mnWidth =
        static_cast<int>(std::lround(static_cast<float>(settings->GetWidth()) * frustumScale));
    frustumConfig.mnHeight =
        static_cast<int>(std::lround(static_cast<float>(settings->GetHeight()) * frustumScale));
    frustumConfig.mfKeyFrameSize = viewer.mfKeyFrameSize;
    frustumConfig.mfCameraSize = viewer.mfCameraSize;

    if (!frustumConfig.IsValid())
    {
        std::cerr << "[ERROR][Main] Invalid camera frustum config from settings file: "
                  << settings->GetConfigFile() << std::endl;
        return 1;
    }

#if QT_VERSION < QT_VERSION_CHECK(6, 0, 0)
    QApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
#endif

    // 必须在创建 QApplication 之前配置 OpenGL 3.3 Core Profile
    QSurfaceFormat format;
    format.setDepthBufferSize(24);
    format.setSamples(4);
    format.setVersion(3, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);

    auto bridge = std::make_shared<VisualDataBridge>();
    auto adapter = std::make_shared<ViewerAdapter>(bridge);
    auto control = std::make_shared<PlaybackControl>();

    // 按值捕获 shared_ptr，避免 bridge 生命周期长于栈变量引发悬空引用
    ControlCallbacks callbacks;
    callbacks.mOnStart = [control]()
    {
        control->mbStepRequested = false;
        control->mbPaused = false;
    };
    callbacks.mOnPause = [control]()
    {
        control->mbPaused = true;
        control->mbStepRequested = false;
    };
    callbacks.mOnStep = [control]()
    {
        control->mbPaused = true;
        control->mbStepRequested = true;
    };
    callbacks.mOnReset = [control]()
    {
        control->mbStepRequested = false;
        control->mbRestartRequested = true;
        control->mbPaused = false;
    };
    callbacks.mOnStop = [control]()
    {
        control->mbStopRequested = true;
        control->mbStepRequested = false;
        control->mbPaused = false;
    };
    bridge->SetCallbacks(callbacks);

    Viewer window(bridge, frustumConfig);
    window.show();

    std::atomic<bool> isLoopOk{true};
    std::thread worker([&]()
    {
        isLoopOk = RunDatasetLoop(
            *slam,
            imageFiles,
            cameraTimestamps,
            imuTimestamps,
            accelerations,
            gyroscopes,
            initialImuIndex,
            control.get(),
            adapter,
            bridge);
    });

    const int exitCode = app.exec();
    control->mbStopRequested = true;
    control->mbPaused = false;
    if (worker.joinable())
        worker.join();

    bridge->SetCallbacks({});
    return (exitCode != 0) ? exitCode : (isLoopOk.load() ? 0 : 1);
#else
    const bool isLoopOk = RunDatasetLoop(
        *slam,
        imageFiles,
        cameraTimestamps,
        imuTimestamps,
        accelerations,
        gyroscopes,
        initialImuIndex,
        nullptr);

    return isLoopOk ? 0 : 1;
#endif
}