#include "MainWindow.h"

#include <cmath>

#include <QCloseEvent>
#include <QFileDialog>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QSizePolicy>
#include <QSlider>
#include <QSplitter>
#include <QStatusBar>
#include <QToolButton>
#include <QVBoxLayout>

namespace vio_ui {

namespace {
constexpr float kRadToDeg = 57.29577951308232f;

QString badgeStyleForState(TrackingState state) {
    QString bg = "#64748b";
    if (state == TrackingState::OK || state == TrackingState::OKKlt) {
        bg = "#16a34a";
    } else if (state == TrackingState::RecentlyLost) {
        bg = "#d97706";
    } else if (state == TrackingState::Lost) {
        bg = "#dc2626";
    }
    return QString(
        "QLabel { background-color: %1; color: #ffffff; font-weight: bold;"
        " border-radius: 4px; padding: 6px 10px; font-size: 13px; }").arg(bg);
}

}  // namespace

MainWindow::MainWindow(std::shared_ptr<VisualDataBridge> bridge,
                       QWidget* parent)
    : QMainWindow(parent),
      m_bridge(std::move(bridge)) {
    setWindowTitle(QStringLiteral("VIO Visualizer - Mono-IMU"));
    resize(1380, 820);

    applyLightTheme();
    setupUi();

    m_timer = new QTimer(this);
    connect(m_timer, &QTimer::timeout, this, &MainWindow::onTick);
    m_timer->start(33);  // ~30 Hz UI refresh
}

void MainWindow::applyLightTheme() {
    setStyleSheet(R"(
        QMainWindow, QWidget {
            background-color: #ffffff;
            color: #1e293b;
            font-size: 12px;
        }
        QLabel, QCheckBox, QSlider {
            background-color: transparent;
        }
        QFrame#panelToolbar {
            background-color: #f8fafc;
            border: 1px solid #cbd5e1;
            border-radius: 6px;
        }
        QToolButton {
            background-color: #ffffff;
            border: 1px solid #cbd5e1;
            border-radius: 4px;
            padding: 4px 6px;
            color: #1e293b;
            font-weight: 500;
        }
        QToolButton:hover {
            background-color: #eff6ff;
            border-color: #60a5fa;
            color: #1d4ed8;
        }
        QToolButton:pressed {
            background-color: #dbeafe;
            border-color: #3b82f6;
        }
        QGroupBox {
            background-color: #ffffff;
            border: 1px solid #cbd5e1;
            border-radius: 6px;
            margin-top: 10px;
            padding: 10px 8px 8px 8px;
            font-weight: bold;
            color: #0f172a;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: 10px;
            padding: 0 4px;
            background-color: #ffffff;
        }
        QCheckBox {
            spacing: 6px;
            padding: 2px 0;
            color: #1e293b;
        }
        QScrollArea {
            background-color: #ffffff;
            border: none;
        }
        QScrollBar:vertical {
            background: #f8fafc;
            width: 8px;
            border-radius: 4px;
        }
        QScrollBar::handle:vertical {
            background: #cbd5e1;
            border-radius: 4px;
            min-height: 24px;
        }
        QScrollBar::handle:vertical:hover {
            background: #94a3b8;
        }
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
            height: 0px;
        }
        QStatusBar {
            background-color: #f8fafc;
            border-top: 1px solid #e2e8f0;
            color: #475569;
        }
        QSplitter::handle {
            background-color: #e2e8f0;
            width: 2px;
        }
    )");
}

void MainWindow::setupUi() {
    auto* splitter = new QSplitter(Qt::Horizontal, this);

    // 左侧容器：左上角图像 -> 图像下方工具栏 -> 可滚动状态与显示选项
    auto* leftPanel = new QWidget(splitter);
    leftPanel->setMinimumWidth(370);
    leftPanel->setMaximumWidth(560);
    auto* leftLayout = new QVBoxLayout(leftPanel);
    leftLayout->setContentsMargins(8, 8, 8, 8);
    leftLayout->setSpacing(8);

    // 右侧轨迹与地图窗口（需先创建，供左侧显示选项绑定信号）
    m_mapWidget = new MapGLWidget(splitter);

    // 1. 左上角：相机图像
    auto* imgGroup = new QGroupBox(QStringLiteral("Tracking Frame"), leftPanel);
    auto* imgLayout = new QVBoxLayout(imgGroup);
    imgLayout->setContentsMargins(4, 4, 4, 4);
    m_imageWidget = new ImageViewWidget(imgGroup);
    m_imageWidget->setMinimumHeight(210);
    imgLayout->addWidget(m_imageWidget);
    leftLayout->addWidget(imgGroup, 0);

    // 2. 图像下方：工具栏
    leftLayout->addWidget(createToolbarPanel(leftPanel), 0);

    // 3. 工具栏下方可滚动区域：状态信息 + 显示选项
    auto* infoContainer = new QWidget();
    auto* infoLayout = new QVBoxLayout(infoContainer);
    infoLayout->setContentsMargins(0, 0, 2, 0);
    infoLayout->setSpacing(10);

    // 3.1 System Status
    auto* statusGroup = new QGroupBox(QStringLiteral("System Status"), infoContainer);
    auto* statusLayout = new QVBoxLayout(statusGroup);
    m_stateBadge = new QLabel(QStringLiteral("NOT INITIALIZED"), statusGroup);
    m_stateBadge->setAlignment(Qt::AlignCenter);
    m_stateBadge->setStyleSheet(badgeStyleForState(TrackingState::NotInitialized));
    statusLayout->addWidget(m_stateBadge);

    auto* grid = new QGridLayout();
    grid->setHorizontalSpacing(10);
    grid->setVerticalSpacing(5);
    auto addRow = [&](int row, const QString& title, QLabel*& valLabel) {
        auto* k = new QLabel(title, statusGroup);
        k->setStyleSheet("color: #64748b;");
        valLabel = new QLabel(QStringLiteral("-"), statusGroup);
        valLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        valLabel->setStyleSheet("font-family: monospace; color: #0f172a;");
        grid->addWidget(k, row, 0);
        grid->addWidget(valLabel, row, 1);
    };

    addRow(0, QStringLiteral("FPS"), m_fpsLabel);
    addRow(1, QStringLiteral("Track Time"), m_trackTimeLabel);
    addRow(2, QStringLiteral("KeyFrames"), m_kfCountLabel);
    addRow(3, QStringLiteral("MapPoints"), m_mpCountLabel);
    addRow(4, QStringLiteral("Matched / ORB"), m_featLabel);
    addRow(5, QStringLiteral("Position (m)"), m_posLabel);
    addRow(6, QStringLiteral("Speed (m/s)"), m_speedLabel);
    addRow(7, QStringLiteral("RPY (deg)"), m_rpyLabel);
    statusLayout->addLayout(grid);
    infoLayout->addWidget(statusGroup);

    // 3.2 Display Options
    auto* dispGroup = new QGroupBox(QStringLiteral("Display Options"), infoContainer);
    auto* dispLayout = new QVBoxLayout(dispGroup);

    auto* chkGrid = new QCheckBox(QStringLiteral("Show Ground Grid"), dispGroup);
    chkGrid->setChecked(true);
    connect(chkGrid, &QCheckBox::toggled, m_mapWidget, &MapGLWidget::SetShowGrid);

    auto* chkAxes = new QCheckBox(QStringLiteral("Show World Axes"), dispGroup);
    chkAxes->setChecked(true);
    connect(chkAxes, &QCheckBox::toggled, m_mapWidget, &MapGLWidget::SetShowAxes);

    auto* chkTraj = new QCheckBox(QStringLiteral("Show Trajectory"), dispGroup);
    chkTraj->setChecked(true);
    connect(chkTraj, &QCheckBox::toggled, m_mapWidget, &MapGLWidget::SetShowTrajectory);

    auto* chkKf = new QCheckBox(QStringLiteral("Show KeyFrames"), dispGroup);
    chkKf->setChecked(true);
    connect(chkKf, &QCheckBox::toggled, m_mapWidget, &MapGLWidget::SetShowKeyFrames);

    auto* chkMp = new QCheckBox(QStringLiteral("Show MapPoints"), dispGroup);
    chkMp->setChecked(true);
    connect(chkMp, &QCheckBox::toggled, m_mapWidget, &MapGLWidget::SetShowMapPoints);

    m_chkFollow = new QCheckBox(QStringLiteral("Follow Camera"), dispGroup);
    m_chkFollow->setChecked(false);
    connect(m_chkFollow, &QCheckBox::toggled, m_mapWidget, &MapGLWidget::SetFollowCamera);

    auto* chkZUp = new QCheckBox(QStringLiteral("Z-Up World (Uncheck: Y-Down)"), dispGroup);
    chkZUp->setChecked(true);
    connect(chkZUp, &QCheckBox::toggled, m_mapWidget, &MapGLWidget::SetZUpWorld);

    dispLayout->addWidget(chkGrid);
    dispLayout->addWidget(chkAxes);
    dispLayout->addWidget(chkTraj);
    dispLayout->addWidget(chkKf);
    dispLayout->addWidget(chkMp);
    dispLayout->addWidget(m_chkFollow);
    dispLayout->addWidget(chkZUp);

    auto* sliderGrid = new QGridLayout();
    auto* ptSlider = new QSlider(Qt::Horizontal, dispGroup);
    ptSlider->setRange(1, 10);
    ptSlider->setValue(3);
    auto* ptVal = new QLabel(QStringLiteral("3 px"), dispGroup);
    connect(ptSlider, &QSlider::valueChanged, this, [this, ptVal](int v) {
        m_mapWidget->SetPointSize(static_cast<float>(v));
        ptVal->setText(QString("%1 px").arg(v));
    });
    sliderGrid->addWidget(new QLabel(QStringLiteral("Point Size"), dispGroup), 0, 0);
    sliderGrid->addWidget(ptSlider, 0, 1);
    sliderGrid->addWidget(ptVal, 0, 2);

    auto* frSlider = new QSlider(Qt::Horizontal, dispGroup);
    frSlider->setRange(5, 100);
    frSlider->setValue(25);
    auto* frVal = new QLabel(QStringLiteral("0.25"), dispGroup);
    connect(frSlider, &QSlider::valueChanged, this, [this, frVal](int v) {
        const float s = static_cast<float>(v) / 100.0f;
        m_mapWidget->SetFrustumScale(s);
        frVal->setText(QString::number(s, 'f', 2));
    });
    sliderGrid->addWidget(new QLabel(QStringLiteral("Frustum"), dispGroup), 1, 0);
    sliderGrid->addWidget(frSlider, 1, 1);
    sliderGrid->addWidget(frVal, 1, 2);

    dispLayout->addLayout(sliderGrid);
    infoLayout->addWidget(dispGroup);
    infoLayout->addStretch(1);

    auto* scrollArea = new QScrollArea(leftPanel);
    scrollArea->setWidgetResizable(true);
    scrollArea->setWidget(infoContainer);
    scrollArea->setFrameShape(QFrame::NoFrame);
    leftLayout->addWidget(scrollArea, 1);

    // 装配主分栏：左面板，右轨迹地图
    splitter->addWidget(leftPanel);
    splitter->addWidget(m_mapWidget);
    splitter->setStretchFactor(0, 1);
    splitter->setStretchFactor(1, 3);
    splitter->setSizes({410, 970});
    setCentralWidget(splitter);

    m_modeLabel = new QLabel(QStringLiteral("MODE: MONO-IMU"), this);
    m_modeLabel->setStyleSheet("color: #334155; font-weight: bold; padding-right: 6px;");
    statusBar()->addPermanentWidget(m_modeLabel);
    statusBar()->showMessage(
        QStringLiteral("Left drag: orbit | Right/Middle drag: pan | Wheel: zoom | Double-click: reset view"));
}

QWidget* MainWindow::createToolbarPanel(QWidget* parent) {
    auto* panel = new QFrame(parent);
    panel->setObjectName(QStringLiteral("panelToolbar"));

    auto* outer = new QVBoxLayout(panel);
    outer->setContentsMargins(6, 6, 6, 6);
    outer->setSpacing(6);

    auto makeBtn = [panel](const QString& text) {
        auto* btn = new QToolButton(panel);
        btn->setText(text);
        btn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        btn->setMinimumHeight(28);
        btn->setCursor(Qt::PointingHandCursor);
        return btn;
    };

    // 第一行：控制按钮
    auto* ctrlRow = new QHBoxLayout();
    ctrlRow->setSpacing(4);
    auto* btnStart = makeBtn(QStringLiteral("Start"));
    auto* btnPause = makeBtn(QStringLiteral("Pause"));
    auto* btnReset = makeBtn(QStringLiteral("Reset"));
    auto* btnConfig = makeBtn(QStringLiteral("Load Config"));
    auto* btnSave = makeBtn(QStringLiteral("Save Map"));
    ctrlRow->addWidget(btnStart);
    ctrlRow->addWidget(btnPause);
    ctrlRow->addWidget(btnReset);
    ctrlRow->addWidget(btnConfig);
    ctrlRow->addWidget(btnSave);

    // 第二行：视角预设
    auto* viewRow = new QHBoxLayout();
    viewRow->setSpacing(4);
    auto* btnTop = makeBtn(QStringLiteral("Top"));
    auto* btnFront = makeBtn(QStringLiteral("Front"));
    auto* btnSide = makeBtn(QStringLiteral("Side"));
    auto* btnPersp = makeBtn(QStringLiteral("Reset View"));
    viewRow->addWidget(btnTop);
    viewRow->addWidget(btnFront);
    viewRow->addWidget(btnSide);
    viewRow->addWidget(btnPersp);

    outer->addLayout(ctrlRow);
    outer->addLayout(viewRow);

    connect(btnStart, &QToolButton::clicked, this, &MainWindow::onStartClicked);
    connect(btnPause, &QToolButton::clicked, this, &MainWindow::onPauseClicked);
    connect(btnReset, &QToolButton::clicked, this, &MainWindow::onResetClicked);
    connect(btnConfig, &QToolButton::clicked, this, &MainWindow::onLoadConfigClicked);
    connect(btnSave, &QToolButton::clicked, this, &MainWindow::onSaveMapClicked);

    connect(btnTop, &QToolButton::clicked, this, [this]() {
        m_chkFollow->setChecked(false);
        m_mapWidget->ApplyViewPreset(MapGLWidget::ViewPreset::Top);
    });
    connect(btnFront, &QToolButton::clicked, this, [this]() {
        m_chkFollow->setChecked(false);
        m_mapWidget->ApplyViewPreset(MapGLWidget::ViewPreset::Front);
    });
    connect(btnSide, &QToolButton::clicked, this, [this]() {
        m_chkFollow->setChecked(false);
        m_mapWidget->ApplyViewPreset(MapGLWidget::ViewPreset::Side);
    });
    connect(btnPersp, &QToolButton::clicked, this, [this]() {
        m_chkFollow->setChecked(false);
        m_mapWidget->ApplyViewPreset(MapGLWidget::ViewPreset::Perspective);
    });

    return panel;
}

void MainWindow::onTick() {
    m_bridge->PullSnapshot(m_snapshot);
    applyTelemetry(m_snapshot.telemetry);

    if (m_snapshot.frameChanged) {
        m_imageWidget->SetFrame(m_snapshot.frameImage);
    }
    if (m_snapshot.mapChanged) {
        m_mapWidget->UpdateMapData(m_snapshot.mapPoints,
                                   m_snapshot.keyFrames,
                                   m_snapshot.trajectory);
    }
    m_mapWidget->UpdateCurrentPose(m_snapshot.telemetry.currentTwc);
}

void MainWindow::applyTelemetry(const Telemetry& tel) {
    m_stateBadge->setText(QString::fromUtf8(TrackingStateToString(tel.state)));
    m_stateBadge->setStyleSheet(badgeStyleForState(tel.state));

    m_fpsLabel->setText(QString::number(tel.fps, 'f', 1));
    m_trackTimeLabel->setText(QString("%1 ms").arg(tel.trackingTimeMs, 0, 'f', 1));
    m_kfCountLabel->setText(QString::number(tel.totalKeyFrames));
    m_mpCountLabel->setText(QString::number(tel.totalMapPoints));
    m_featLabel->setText(QString("%1 / %2").arg(tel.matchedFeatures).arg(tel.extractedFeatures));

    const Eigen::Vector3f p = tel.currentTwc.block<3, 1>(0, 3);
    m_posLabel->setText(QString("%1, %2, %3")
                            .arg(p.x(), 0, 'f', 2)
                            .arg(p.y(), 0, 'f', 2)
                            .arg(p.z(), 0, 'f', 2));
    m_speedLabel->setText(QString::number(tel.velocity.norm(), 'f', 2));

    const Eigen::Matrix3f R = tel.currentTwc.block<3, 3>(0, 0);
    const float sy = std::sqrt(R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0));
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    if (sy > 1e-6f) {
        roll  = std::atan2(R(2, 1), R(2, 2));
        pitch = std::atan2(-R(2, 0), sy);
        yaw   = std::atan2(R(1, 0), R(0, 0));
    } else {
        roll  = std::atan2(-R(1, 2), R(1, 1));
        pitch = std::atan2(-R(2, 0), sy);
    }
    m_rpyLabel->setText(QString("%1, %2, %3")
                            .arg(roll * kRadToDeg, 0, 'f', 1)
                            .arg(pitch * kRadToDeg, 0, 'f', 1)
                            .arg(yaw * kRadToDeg, 0, 'f', 1));

    if (!tel.statusMessage.empty()) {
        statusBar()->showMessage(QString::fromStdString(tel.statusMessage));
    }
}

void MainWindow::onStartClicked() {
    auto cb = m_bridge->GetCallbacks();
    if (cb.onStart) {
        cb.onStart();
        statusBar()->showMessage(QStringLiteral("Running (Mono-IMU)"));
    } else {
        statusBar()->showMessage(QStringLiteral("No VIO backend connected (onStart unset)"));
    }
}

void MainWindow::onPauseClicked() {
    auto cb = m_bridge->GetCallbacks();
    if (cb.onPause) {
        cb.onPause();
        statusBar()->showMessage(QStringLiteral("Paused"));
    } else {
        statusBar()->showMessage(QStringLiteral("No VIO backend connected (onPause unset)"));
    }
}

void MainWindow::onResetClicked() {
    m_bridge->Clear();
    m_mapWidget->ClearData();
    m_imageWidget->Clear();

    auto cb = m_bridge->GetCallbacks();
    if (cb.onReset) {
        cb.onReset();
    }
    statusBar()->showMessage(QStringLiteral("Map Reset"));
}

void MainWindow::onSaveMapClicked() {
    const QString path = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("Save Atlas / Map"),
        QStringLiteral("map.osa"),
        QStringLiteral("Map Files (*.osa *.bin *.pcd);;All Files (*)"));
    if (path.isEmpty()) {
        return;
    }
    auto cb = m_bridge->GetCallbacks();
    if (cb.onSaveMap) {
        cb.onSaveMap(path.toStdString());
        statusBar()->showMessage(QString("Save requested: %1").arg(path));
    } else {
        statusBar()->showMessage(QStringLiteral("No VIO backend connected (onSaveMap unset)"));
    }
}

void MainWindow::onLoadConfigClicked() {
    const QString path = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("Select Mono-IMU YAML Config"),
        QString(),
        QStringLiteral("YAML Files (*.yaml *.yml);;All Files (*)"));
    if (path.isEmpty()) {
        return;
    }
    auto cb = m_bridge->GetCallbacks();
    if (cb.onLoadConfig) {
        cb.onLoadConfig(path.toStdString());
        statusBar()->showMessage(QString("Loaded config: %1").arg(path));
    } else {
        statusBar()->showMessage(QStringLiteral("Connect VioAdapter::onLoadConfig to start Mono-IMU VIO"));
    }
}

void MainWindow::closeEvent(QCloseEvent* event) {
    if (m_timer) {
        m_timer->stop();
    }
    auto cb = m_bridge->GetCallbacks();
    if (cb.onStop) {
        cb.onStop();
    }
    QMainWindow::closeEvent(event);
}

}  // namespace vio_ui