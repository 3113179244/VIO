#ifndef VIO_VIEWER_H
#define VIO_VIEWER_H

#include "ViewerData.h"

#include <QMainWindow>

#include <memory>
#include <string>

class ImageViewer;
class MapDrawer;
class QCheckBox;
class QCloseEvent;
class QLabel;
class QTimer;
class QWidget;

/**
 * @brief VIO Qt 可视化主窗口，负责组织图像显示、三维地图、状态栏与控制交互。
 */
class Viewer : public QMainWindow
{
    Q_OBJECT

public:
    /**
     * @brief 构造可视化主窗口并启动定时快照轮询。
     * @param bridge 线程安全的可视化数据桥接器（应非空）。
     * @param frustumConfig 相机视锥配置参数（pixel 与 m）。
     * @param parent 父控件指针（可为空）。
     */
    explicit Viewer(std::shared_ptr<VisualDataBridge> bridge,
                    const CameraFrustumConfig& frustumConfig,
                    QWidget* parent = nullptr);

    /**
     * @brief 默认析构函数。
     */
    ~Viewer() override = default;

protected:
    /**
     * @brief 窗口关闭事件回调，停止刷新定时器并通知后台线程退出。
     * @param event 关闭事件对象指针。
     */
    void closeEvent(QCloseEvent* event) override;

private slots:
    /**
     * @brief 定时从桥接器拉取增量快照，仅在数据变化时刷新对应界面部件。
     */
    void OnTick();

    /**
     * @brief 响应“Start”按钮点击，触发后台开始/继续回调。
     */
    void OnStartClicked();

    /**
     * @brief 响应“Pause”按钮点击，触发后台暂停回调。
     */
    void OnPauseClicked();

    /**
     * @brief 响应“Reset”按钮点击，先触发后台重置再递增代际清空画面与缓冲。
     */
    void OnResetClicked();

    /**
     * @brief 响应“Step”按钮点击，触发后台单步回调。
     */
    void OnStepClicked();

private:
    /**
     * @brief 构建主分栏界面布局并绑定显示选项与预设视角信号槽。
     */
    void SetupUi();

    /**
     * @brief 创建左侧图像下方的运行控制与视角预设工具栏面板。
     * @param parent 工具栏父控件指针。
     * @return 构建完成的工具栏 QWidget 指针（所有权归 parent 管理）。
     */
    QWidget* CreateToolbarPanel(QWidget* parent);

    /**
     * @brief 应用浅色界面样式表。
     */
    void ApplyLightTheme();

    /**
     * @brief 将遥测数据刷新至状态徽章、数值标签与状态栏（非有限位姿/速度安全回退为 "-"）。
     * @param telemetry 最新遥测结构体引用。
     */
    void ApplyTelemetry(const Telemetry& telemetry);

    std::shared_ptr<VisualDataBridge> mpBridge;
    CameraFrustumConfig mFrustumConfig;
    VisualSnapshot mSnapshot;
    std::string msLastStatusMessage;
    QTimer* mpTimer = nullptr;

    MapDrawer* mpMapWidget = nullptr;
    ImageViewer* mpImageWidget = nullptr;

    QLabel* mpStateBadge = nullptr;
    QLabel* mpFpsLabel = nullptr;
    QLabel* mpTrackTimeLabel = nullptr;
    QLabel* mpKfCountLabel = nullptr;
    QLabel* mpMpCountLabel = nullptr;
    QLabel* mpFeatLabel = nullptr;
    QLabel* mpPosLabel = nullptr;
    QLabel* mpSpeedLabel = nullptr;
    QLabel* mpRpyLabel = nullptr;
    QLabel* mpModeLabel = nullptr;

    QCheckBox* mpChkFollow = nullptr;
};

#endif  // VIO_VIEWER_H