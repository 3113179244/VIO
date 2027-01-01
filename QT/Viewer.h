#pragma once

#include <memory>

#include <QCheckBox>
#include <QLabel>
#include <QMainWindow>
#include <QTimer>

#include "ImageViewer.h"
#include "MapDrawer.h"
#include "ViewerData.h"

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(std::shared_ptr<VisualDataBridge> bridge,
                        const CameraFrustumConfig& frustumConfig,
                        QWidget* parent = nullptr);
    ~MainWindow() override = default;

protected:
    void closeEvent(QCloseEvent* event) override;

private slots:
    void onTick();
    void onStartClicked();
    void onPauseClicked();
    void onResetClicked();
    void onStepClicked();

private:
    void setupUi();
    QWidget* createToolbarPanel(QWidget* parent);
    void applyLightTheme();
    void applyTelemetry(const Telemetry& tel);

    std::shared_ptr<VisualDataBridge> m_bridge;
    CameraFrustumConfig m_frustumConfig;
    VisualSnapshot m_snapshot;
    QTimer* m_timer = nullptr;

    MapGLWidget* m_mapWidget = nullptr;
    ImageViewWidget* m_imageWidget = nullptr;

    QLabel* m_stateBadge = nullptr;
    QLabel* m_fpsLabel = nullptr;
    QLabel* m_trackTimeLabel = nullptr;
    QLabel* m_kfCountLabel = nullptr;
    QLabel* m_mpCountLabel = nullptr;
    QLabel* m_featLabel = nullptr;
    QLabel* m_posLabel = nullptr;
    QLabel* m_speedLabel = nullptr;
    QLabel* m_rpyLabel = nullptr;
    QLabel* m_modeLabel = nullptr;

    QCheckBox* m_chkFollow = nullptr;
};
