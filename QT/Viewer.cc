#include "Viewer.h"

#include "ImageViewer.h"
#include "MapDrawer.h"

#include <QCheckBox>
#include <QCloseEvent>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSlider>
#include <QSplitter>
#include <QStatusBar>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <cmath>
#include <iostream>
#include <utility>

static constexpr float kRadToDeg = 57.29577951308232f;
static constexpr int kUiRefreshIntervalMs = 33;

/**
 * @brief 根据跟踪状态枚举生成状态徽章的 Qt 样式表字符串。
 * @param state 当前跟踪状态枚举。
 * @return 包含背景色与字号的 QStyleSheet 字符串。
 */
static QString BadgeStyleForState(TrackingState state)
{
    QString bg = "#64748b";
    if (state == TrackingState::OK || state == TrackingState::OKKlt)
    {
        bg = "#16a34a";
    }
    else if (state == TrackingState::RecentlyLost)
    {
        bg = "#d97706";
    }
    else if (state == TrackingState::Lost)
    {
        bg = "#dc2626";
    }
    return QString(
               "QLabel { background-color: %1; color: #ffffff; font-weight: bold;"
               " border-radius: 4px; padding: 6px 10px; font-size: 13px; }")
        .arg(bg);
}

Viewer::Viewer(std::shared_ptr<VisualDataBridge> bridge,
               const CameraFrustumConfig& frustumConfig,
               QWidget* parent)
    : QMainWindow(parent),
      mpBridge(std::move(bridge)),
      mFrustumConfig(frustumConfig)
{
    if (!mpBridge)
    {
        std::cerr << "[ERROR][Viewer] VisualDataBridge pointer is null."
                  << std::endl;
    }

    setWindowTitle(QStringLiteral("VIO Visualizer - Mono-IMU"));
    resize(2034, 1181);

    ApplyLightTheme();
    SetupUi();

    mpTimer = new QTimer(this);
    connect(mpTimer, &QTimer::timeout, this, &Viewer::OnTick);
    mpTimer->start(kUiRefreshIntervalMs); // ~30 Hz UI refresh
}

void Viewer::ApplyLightTheme()
{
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

void Viewer::SetupUi()
{
    auto* splitter = new QSplitter(Qt::Horizontal, this);

    // 左侧容器：左上角图像 -> 图像下方工具栏 -> 可滚动状态与显示选项
    auto* leftPanel = new QWidget(splitter);
    leftPanel->setMinimumWidth(370);
    leftPanel->setMaximumWidth(560);
    auto* leftLayout = new QVBoxLayout(leftPanel);
    leftLayout->setContentsMargins(8, 8, 8, 8);
    leftLayout->setSpacing(8);

    // 右侧轨迹与地图窗口（需先创建，供左侧显示选项绑定信号）
    mpMapWidget = new MapDrawer(mFrustumConfig, splitter);

    // 1. 左上角：相机图像
    auto* imgGroup = new QGroupBox(QStringLiteral("Tracking Frame"), leftPanel);
    auto* imgLayout = new QVBoxLayout(imgGroup);
    imgLayout->setContentsMargins(4, 4, 4, 4);
    mpImageWidget = new ImageViewer(imgGroup);
    mpImageWidget->setMinimumHeight(512);
    imgLayout->addWidget(mpImageWidget);
    leftLayout->addWidget(imgGroup, 0);

    // 2. 图像下方：工具栏
    leftLayout->addWidget(CreateToolbarPanel(leftPanel), 0);

    // 3. 工具栏下方可滚动区域：状态信息 + 显示选项
    auto* infoContainer = new QWidget();
    auto* infoLayout = new QVBoxLayout(infoContainer);
    infoLayout->setContentsMargins(0, 0, 2, 0);
    infoLayout->setSpacing(10);

    // 3.1 System Status
    auto* statusGroup = new QGroupBox(QStringLiteral("System Status"), infoContainer);
    auto* statusLayout = new QVBoxLayout(statusGroup);
    mpStateBadge = new QLabel(QStringLiteral("NOT INITIALIZED"), statusGroup);
    mpStateBadge->setAlignment(Qt::AlignCenter);
    mpStateBadge->setStyleSheet(BadgeStyleForState(TrackingState::NotInitialized));
    statusLayout->addWidget(mpStateBadge);

    auto* grid = new QGridLayout();
    grid->setHorizontalSpacing(10);
    grid->setVerticalSpacing(5);
    auto addRow = [&](int row, const QString& title, QLabel*& valLabel)
    {
        auto* k = new QLabel(title, statusGroup);
        k->setStyleSheet("color: #64748b;");
        valLabel = new QLabel(QStringLiteral("-"), statusGroup);
        valLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        valLabel->setStyleSheet("font-family: monospace; color: #0f172a;");
        grid->addWidget(k, row, 0);
        grid->addWidget(valLabel, row, 1);
    };

    addRow(0, QStringLiteral("FPS"), mpFpsLabel);
    addRow(1, QStringLiteral("Track Time"), mpTrackTimeLabel);
    addRow(2, QStringLiteral("KeyFrames"), mpKfCountLabel);
    addRow(3, QStringLiteral("MapPoints"), mpMpCountLabel);
    addRow(4, QStringLiteral("Matched / ORB"), mpFeatLabel);
    addRow(5, QStringLiteral("Position (m)"), mpPosLabel);
    addRow(6, QStringLiteral("Speed (m/s)"), mpSpeedLabel);
    addRow(7, QStringLiteral("RPY (deg)"), mpRpyLabel);
    statusLayout->addLayout(grid);
    infoLayout->addWidget(statusGroup);

    // 3.2 Display Options
    auto* dispGroup = new QGroupBox(QStringLiteral("Display Options"), infoContainer);
    auto* dispLayout = new QVBoxLayout(dispGroup);

    auto* chkGrid = new QCheckBox(QStringLiteral("Show Ground Grid"), dispGroup);
    chkGrid->setChecked(true);
    connect(chkGrid, &QCheckBox::toggled, mpMapWidget, &MapDrawer::SetShowGrid);

    auto* chkAxes = new QCheckBox(QStringLiteral("Show World Axes"), dispGroup);
    chkAxes->setChecked(false);
    connect(chkAxes, &QCheckBox::toggled, mpMapWidget, &MapDrawer::SetShowAxes);

    auto* chkTraj = new QCheckBox(QStringLiteral("Show Trajectory"), dispGroup);
    chkTraj->setChecked(true);
    connect(chkTraj, &QCheckBox::toggled, mpMapWidget, &MapDrawer::SetShowTrajectory);

    auto* chkKf = new QCheckBox(QStringLiteral("Show KeyFrames"), dispGroup);
    chkKf->setChecked(true);
    connect(chkKf, &QCheckBox::toggled, mpMapWidget, &MapDrawer::SetShowKeyFrames);

    auto* chkMp = new QCheckBox(QStringLiteral("Show MapPoints"), dispGroup);
    chkMp->setChecked(true);
    connect(chkMp, &QCheckBox::toggled, mpMapWidget, &MapDrawer::SetShowMapPoints);

    mpChkFollow = new QCheckBox(QStringLiteral("Follow Camera"), dispGroup);
    mpChkFollow->setChecked(false);
    connect(mpChkFollow, &QCheckBox::toggled, mpMapWidget, &MapDrawer::SetFollowCamera);
    connect(mpMapWidget, &MapDrawer::FollowCameraChanged, this, [this](bool isEnabled)
    {
        const QSignalBlocker blocker(mpChkFollow);
        mpChkFollow->setChecked(isEnabled);
    });

    auto* chkZUp = new QCheckBox(QStringLiteral("Z-Up World (Uncheck: Y-Down)"), dispGroup);
    chkZUp->setChecked(false);
    connect(chkZUp, &QCheckBox::toggled, mpMapWidget, &MapDrawer::SetZUpWorld);

    dispLayout->addWidget(chkGrid);
    dispLayout->addWidget(chkAxes);
    dispLayout->addWidget(chkTraj);
    dispLayout->addWidget(chkKf);
    dispLayout->addWidget(chkMp);
    dispLayout->addWidget(mpChkFollow);
    dispLayout->addWidget(chkZUp);

    auto* sliderGrid = new QGridLayout();
    auto* ptSlider = new QSlider(Qt::Horizontal, dispGroup);
    ptSlider->setRange(1, 10);
    ptSlider->setValue(3);
    auto* ptVal = new QLabel(QStringLiteral("3 px"), dispGroup);
    connect(ptSlider, &QSlider::valueChanged, this, [this, ptVal](int v)
    {
        mpMapWidget->SetPointSize(static_cast<float>(v));
        ptVal->setText(QString("%1 px").arg(v));
    });
    sliderGrid->addWidget(new QLabel(QStringLiteral("Point Size"), dispGroup), 0, 0);
    sliderGrid->addWidget(ptSlider, 0, 1);
    sliderGrid->addWidget(ptVal, 0, 2);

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
    splitter->addWidget(mpMapWidget);
    splitter->setStretchFactor(0, 1);
    splitter->setStretchFactor(1, 3);
    splitter->setSizes({560, 1474});
    setCentralWidget(splitter);

    mpModeLabel = new QLabel(QStringLiteral("MODE: MONO-IMU"), this);
    mpModeLabel->setStyleSheet("color: #334155; font-weight: bold; padding-right: 6px;");
    statusBar()->addPermanentWidget(mpModeLabel);
    statusBar()->showMessage(
        QStringLiteral("Left drag: orbit | Right/Middle drag: pan | Wheel: zoom | Double-click: reset view"));
}

QWidget* Viewer::CreateToolbarPanel(QWidget* parent)
{
    auto* panel = new QFrame(parent);
    panel->setObjectName(QStringLiteral("panelToolbar"));

    auto* outer = new QHBoxLayout(panel);
    outer->setContentsMargins(6, 6, 6, 6);
    outer->setSpacing(6);

    auto makeBtn = [panel](const QString& text)
    {
        auto* btn = new QToolButton(panel);
        btn->setText(text);
        btn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        btn->setMinimumHeight(28);
        btn->setCursor(Qt::PointingHandCursor);
        return btn;
    };

    // 左列：控制按钮
    auto* ctrlCol = new QVBoxLayout();
    ctrlCol->setSpacing(4);
    auto* btnStart = makeBtn(QStringLiteral("Start"));
    auto* btnPause = makeBtn(QStringLiteral("Pause"));
    auto* btnReset = makeBtn(QStringLiteral("Reset"));
    auto* btnStep = makeBtn(QStringLiteral("Step"));
    ctrlCol->addWidget(btnStart);
    ctrlCol->addWidget(btnPause);
    ctrlCol->addWidget(btnReset);
    ctrlCol->addWidget(btnStep);

    // 右列：视角预设按钮
    auto* viewCol = new QVBoxLayout();
    viewCol->setSpacing(4);
    auto* btnTop = makeBtn(QStringLiteral("Top"));
    auto* btnFront = makeBtn(QStringLiteral("Front"));
    auto* btnSide = makeBtn(QStringLiteral("Side"));
    auto* btnPersp = makeBtn(QStringLiteral("Reset View"));
    viewCol->addWidget(btnTop);
    viewCol->addWidget(btnFront);
    viewCol->addWidget(btnSide);
    viewCol->addWidget(btnPersp);

    outer->addLayout(ctrlCol, 1);
    outer->addLayout(viewCol, 1);

    connect(btnStart, &QToolButton::clicked, this, &Viewer::OnStartClicked);
    connect(btnPause, &QToolButton::clicked, this, &Viewer::OnPauseClicked);
    connect(btnReset, &QToolButton::clicked, this, &Viewer::OnResetClicked);
    connect(btnStep, &QToolButton::clicked, this, &Viewer::OnStepClicked);

    connect(btnTop, &QToolButton::clicked, this, [this]()
    {
        mpMapWidget->ApplyViewPreset(MapDrawer::ViewPreset::Top);
    });
    connect(btnFront, &QToolButton::clicked, this, [this]()
    {
        mpMapWidget->ApplyViewPreset(MapDrawer::ViewPreset::Front);
    });
    connect(btnSide, &QToolButton::clicked, this, [this]()
    {
        mpMapWidget->ApplyViewPreset(MapDrawer::ViewPreset::Side);
    });
    connect(btnPersp, &QToolButton::clicked, this, [this]()
    {
        mpMapWidget->ApplyViewPreset(MapDrawer::ViewPreset::Perspective);
    });

    return panel;
}

void Viewer::OnTick()
{
    if (!mpBridge)
    {
        return;
    }

    if (!mpBridge->PullSnapshot(mSnapshot))
    {
        return;
    }

    if (mSnapshot.mbTelemetryChanged)
    {
        ApplyTelemetry(mSnapshot.mTelemetry);
    }

    if (mSnapshot.mbFrameChanged)
    {
        mpImageWidget->SetFrame(
            mSnapshot.mpFrameImage ? *mSnapshot.mpFrameImage : cv::Mat());
    }

    if (mSnapshot.mbMapChanged)
    {
        mpMapWidget->UpdateMapData(mSnapshot.mpMapPoints, mSnapshot.mpKeyFrames);
    }

    if (mSnapshot.mbTrajectoryChanged)
    {
        mpMapWidget->UpdateTrajectory(mSnapshot.mvTrajectory);
    }

    if (mSnapshot.mbPoseChanged)
    {
        mpMapWidget->UpdateCurrentPose(mSnapshot.mTelemetry.mCurrentTwc);
    }
}

void Viewer::ApplyTelemetry(const Telemetry& telemetry)
{
    mpStateBadge->setText(QString::fromUtf8(TrackingStateToString(telemetry.mState)));
    mpStateBadge->setStyleSheet(BadgeStyleForState(telemetry.mState));

    mpFpsLabel->setText(std::isfinite(telemetry.mFps)
                            ? QString::number(telemetry.mFps, 'f', 1)
                            : QStringLiteral("-"));
    mpTrackTimeLabel->setText(std::isfinite(telemetry.mTrackingTimeMs)
                                  ? QString("%1 ms").arg(telemetry.mTrackingTimeMs, 0, 'f', 1)
                                  : QStringLiteral("-"));
    mpKfCountLabel->setText(QString::number(telemetry.mnTotalKeyFrames));
    mpMpCountLabel->setText(QString::number(telemetry.mnTotalMapPoints));
    mpFeatLabel->setText(QString("%1 / %2")
                             .arg(telemetry.mnMatchedFeatures)
                             .arg(telemetry.mnExtractedFeatures));

    if (telemetry.mVelocity.allFinite())
    {
        mpSpeedLabel->setText(QString::number(telemetry.mVelocity.norm(), 'f', 2));
    }
    else
    {
        mpSpeedLabel->setText(QStringLiteral("-"));
    }

    if (telemetry.mCurrentTwc.allFinite())
    {
        const Eigen::Vector3f p = telemetry.mCurrentTwc.block<3, 1>(0, 3);
        mpPosLabel->setText(QString("%1, %2, %3")
                                .arg(p.x(), 0, 'f', 2)
                                .arg(p.y(), 0, 'f', 2)
                                .arg(p.z(), 0, 'f', 2));

        const Eigen::Matrix3f R = telemetry.mCurrentTwc.block<3, 3>(0, 0);
        const float sy = std::sqrt(R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0));
        float roll = 0.0f;
        float pitch = 0.0f;
        float yaw = 0.0f;
        if (sy > 1e-6f)
        {
            roll = std::atan2(R(2, 1), R(2, 2));
            pitch = std::atan2(-R(2, 0), sy);
            yaw = std::atan2(R(1, 0), R(0, 0));
        }
        else
        {
            roll = std::atan2(-R(1, 2), R(1, 1));
            pitch = std::atan2(-R(2, 0), sy);
        }
        mpRpyLabel->setText(QString("%1, %2, %3")
                                .arg(roll * kRadToDeg, 0, 'f', 1)
                                .arg(pitch * kRadToDeg, 0, 'f', 1)
                                .arg(yaw * kRadToDeg, 0, 'f', 1));
    }
    else
    {
        mpPosLabel->setText(QStringLiteral("-"));
        mpRpyLabel->setText(QStringLiteral("-"));
    }

    // 仅在状态消息变化时更新，避免周期刷新覆盖控制按钮提示
    if (!telemetry.msStatusMessage.empty() &&
        telemetry.msStatusMessage != msLastStatusMessage)
    {
        msLastStatusMessage = telemetry.msStatusMessage;
        statusBar()->showMessage(QString::fromStdString(msLastStatusMessage));
    }
}

void Viewer::OnStartClicked()
{
    if (!mpBridge)
    {
        std::cerr << "[ERROR][Viewer] Cannot start: bridge is null." << std::endl;
        statusBar()->showMessage(QStringLiteral("Error: visual bridge is null"));
        return;
    }

    const ControlCallbacks cb = mpBridge->GetCallbacks();
    if (cb.mOnStart)
    {
        cb.mOnStart();
        statusBar()->showMessage(QStringLiteral("Running (Mono-IMU)"));
    }
    else
    {
        statusBar()->showMessage(QStringLiteral("No VIO backend connected (onStart unset)"));
    }
}

void Viewer::OnPauseClicked()
{
    if (!mpBridge)
    {
        std::cerr << "[ERROR][Viewer] Cannot pause: bridge is null." << std::endl;
        statusBar()->showMessage(QStringLiteral("Error: visual bridge is null"));
        return;
    }

    const ControlCallbacks cb = mpBridge->GetCallbacks();
    if (cb.mOnPause)
    {
        cb.mOnPause();
        statusBar()->showMessage(QStringLiteral("Paused"));
    }
    else
    {
        statusBar()->showMessage(QStringLiteral("No VIO backend connected (onPause unset)"));
    }
}

void Viewer::OnResetClicked()
{
    // 先通知后台置位重置请求，再递增代际并清理缓冲，防止在途旧帧闪回
    if (mpBridge)
    {
        const ControlCallbacks cb = mpBridge->GetCallbacks();
        if (cb.mOnReset)
        {
            cb.mOnReset();
        }
        mpBridge->Clear();
    }
    else
    {
        std::cerr << "[ERROR][Viewer] Cannot reset bridge: bridge is null." << std::endl;
    }

    msLastStatusMessage.clear();
    if (mpMapWidget)
    {
        mpMapWidget->ClearData();
    }
    if (mpImageWidget)
    {
        mpImageWidget->Clear();
    }
    statusBar()->showMessage(QStringLiteral("Map Reset"));
}

void Viewer::OnStepClicked()
{
    if (!mpBridge)
    {
        std::cerr << "[ERROR][Viewer] Cannot step: bridge is null." << std::endl;
        statusBar()->showMessage(QStringLiteral("Error: visual bridge is null"));
        return;
    }

    const ControlCallbacks cb = mpBridge->GetCallbacks();
    if (cb.mOnStep)
    {
        cb.mOnStep();
        statusBar()->showMessage(QStringLiteral("Stepped 1 frame (paused)"));
    }
    else
    {
        statusBar()->showMessage(QStringLiteral("No VIO backend connected (onStep unset)"));
    }
}

void Viewer::closeEvent(QCloseEvent* event)
{
    if (mpTimer != nullptr)
    {
        mpTimer->stop();
    }
    if (mpBridge)
    {
        const ControlCallbacks cb = mpBridge->GetCallbacks();
        if (cb.mOnStop)
        {
            cb.mOnStop();
        }
    }
    QMainWindow::closeEvent(event);
}