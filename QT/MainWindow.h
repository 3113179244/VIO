#pragma once

#include <memory>

#include <QCheckBox>
#include <QLabel>
#include <QMainWindow>
#include <QTimer>

#include "ImageViewWidget.h"
#include "MapGLWidget.h"
#include "VisualDataBridge.h"

namespace vio_ui {

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(std::shared_ptr<VisualDataBridge> bridge,
                        QWidget* parent = nullptr);
    ~MainWindow() override = default;

protected:
    void closeEvent(QCloseEvent* event) override;

private slots:
    void onTick();
    void onStartClicked();
    void onPauseClicked();
    void onResetClicked();
    void onSaveMapClicked();
    void onLoadConfigClicked();

private:
    void setupUi();
    QWidget* createToolbarPanel(QWidget* parent);
    void applyLightTheme();
    void applyTelemetry(const Telemetry& tel);

    std::shared_ptr<VisualDataBridge> m_bridge;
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

}  // namespace vio_ui