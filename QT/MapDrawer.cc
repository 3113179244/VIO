#include "MapDrawer.h"

#include <QMouseEvent>
#include <QOpenGLContext>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>

static constexpr float kDegToRad = 0.017453292519943295f;
static constexpr float kPerspectiveFovDeg = 45.0f;
static constexpr float kNearClipPlane = 0.05f;
static constexpr float kFarClipPlane = 500.0f;
static constexpr int kGridHalfCells = 15;
static constexpr int kGridMajorStep = 5;
static constexpr float kWorldAxesLength = 1.2f;
static constexpr float kCameraAxesLengthScale = 1.5f;
static constexpr float kGridLineWidth = 1.0f;
static constexpr float kAxesLineWidth = 2.0f;
static constexpr float kKeyFrameLineWidth = 1.0f;
static constexpr float kTrajectoryLineWidth = 2.5f;
static constexpr float kCameraLineWidth = 2.5f;
static constexpr float kOrbitSensitivityDegPerPx = 0.4f;
static constexpr float kPanScaleFactor = 0.0018f;
static constexpr float kWheelZoomBase = 0.88f;
static constexpr float kWheelDegreesPerStep = 120.0f;
static constexpr float kMinPitchDeg = -89.0f;
static constexpr float kMaxPitchDeg = 89.0f;
static constexpr float kMinDistance = 0.5f;
static constexpr float kMaxDistance = 200.0f;
static constexpr float kMinPointSizePx = 1.0f;
static constexpr float kMaxPointSizePx = 12.0f;
static constexpr float kFollowKeepRatio = 0.85f;
static constexpr float kFollowBlendRatio = 0.15f;
static constexpr float kMinHeightSpan = 1e-3f;

/**
 * @brief 兼容 Qt5 与 Qt6 获取鼠标事件在控件坐标系内的像素位置。
 * @param event 鼠标事件对象指针。
 * @return 控件坐标系下的整数像素坐标（pixel）。
 */
static inline QPoint GetMousePos(const QMouseEvent* event)
{
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
    return event->position().toPoint();
#else
    return event->pos();
#endif
}

// #version 指令必须位于首行，避免严格驱动拒绝前置空行
static constexpr const char* kVertexShaderSrc = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColor;
uniform mat4 uMVP;
uniform float uPointSize;
out vec3 vColor;
void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
    gl_PointSize = uPointSize;
    vColor = aColor;
}
)";

static constexpr const char* kFragmentShaderSrc = R"(#version 330 core
in vec3 vColor;
out vec4 FragColor;
void main() {
    FragColor = vec4(vColor, 1.0);
}
)";

MapDrawer::MapDrawer(const CameraFrustumConfig& frustumConfig,
                     QWidget* parent)
    : QOpenGLWidget(parent),
      mFrustumConfig(frustumConfig)
{
    setMinimumSize(640, 480);
    setFocusPolicy(Qt::StrongFocus);

    if (!mFrustumConfig.IsValid())
    {
        std::cerr << "[WARN][MapDrawer] Invalid CameraFrustumConfig, "
                     "frustum rendering disabled." << std::endl;
    }
}

MapDrawer::~MapDrawer()
{
    CleanupGL();
}

void MapDrawer::CleanupGL()
{
    if (!mbGlInitialized && !mbShaderReady)
    {
        return;
    }

    QOpenGLContext* glContext = context();
    if (glContext == nullptr || !glContext->isValid())
    {
        mbGlInitialized = false;
        mbShaderReady = false;
        return;
    }

    makeCurrent();
    if (mGridVbo.isCreated())   mGridVbo.destroy();
    if (mGridVao.isCreated())   mGridVao.destroy();
    if (mAxesVbo.isCreated())   mAxesVbo.destroy();
    if (mAxesVao.isCreated())   mAxesVao.destroy();
    if (mPointsVbo.isCreated()) mPointsVbo.destroy();
    if (mPointsVao.isCreated()) mPointsVao.destroy();
    if (mKfVbo.isCreated())     mKfVbo.destroy();
    if (mKfVao.isCreated())     mKfVao.destroy();
    if (mTrajVbo.isCreated())   mTrajVbo.destroy();
    if (mTrajVao.isCreated())   mTrajVao.destroy();
    if (mCamVbo.isCreated())    mCamVbo.destroy();
    if (mCamVao.isCreated())    mCamVao.destroy();
    mShader.release();
    mShader.removeAllShaders();
    doneCurrent();

    mbGlInitialized = false;
    mbShaderReady = false;
}

void MapDrawer::initializeGL()
{
    if (!initializeOpenGLFunctions())
    {
        std::cerr << "[ERROR][MapDrawer] Failed to initialize OpenGL 3.3 Core functions."
                  << std::endl;
        return;
    }

    if (context() != nullptr)
    {
        connect(context(), &QOpenGLContext::aboutToBeDestroyed,
                this, &MapDrawer::CleanupGL, Qt::UniqueConnection);
    }

    glClearColor(1.0f, 1.0f, 1.0f, 1.0f);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);

    GLfloat lineRange[2] = {1.0f, 1.0f};
    glGetFloatv(GL_ALIASED_LINE_WIDTH_RANGE, lineRange);
    mfMaxLineWidth = std::max(1.0f, lineRange[1]);

    mShader.removeAllShaders();
    mbShaderReady = false;
    mbBindErrorLogged = false;

    if (!mShader.addShaderFromSourceCode(QOpenGLShader::Vertex, kVertexShaderSrc))
    {
        std::cerr << "[ERROR][MapDrawer] Failed to compile vertex shader: "
                  << mShader.log().toStdString() << std::endl;
        return;
    }

    if (!mShader.addShaderFromSourceCode(QOpenGLShader::Fragment, kFragmentShaderSrc))
    {
        std::cerr << "[ERROR][MapDrawer] Failed to compile fragment shader: "
                  << mShader.log().toStdString() << std::endl;
        mShader.removeAllShaders();
        return;
    }

    if (!mShader.link())
    {
        std::cerr << "[ERROR][MapDrawer] Failed to link shader program: "
                  << mShader.log().toStdString() << std::endl;
        mShader.removeAllShaders();
        return;
    }

    auto initPair = [](QOpenGLVertexArrayObject& vao,
                       QOpenGLBuffer& vbo,
                       QOpenGLBuffer::UsagePattern usage) -> bool
    {
        if (!vao.create())
        {
            return false;
        }
        if (!vbo.create())
        {
            vao.destroy();
            return false;
        }
        vbo.setUsagePattern(usage);
        return true;
    };

    const bool createdAll =
        initPair(mGridVao,   mGridVbo,   QOpenGLBuffer::StaticDraw) &&
        initPair(mAxesVao,   mAxesVbo,   QOpenGLBuffer::StaticDraw) &&
        initPair(mPointsVao, mPointsVbo, QOpenGLBuffer::DynamicDraw) &&
        initPair(mKfVao,     mKfVbo,     QOpenGLBuffer::DynamicDraw) &&
        initPair(mTrajVao,   mTrajVbo,   QOpenGLBuffer::DynamicDraw) &&
        initPair(mCamVao,    mCamVbo,    QOpenGLBuffer::DynamicDraw);

    if (!createdAll)
    {
        std::cerr << "[ERROR][MapDrawer] Failed to create OpenGL VAO/VBO resources."
                  << std::endl;
        mbGlInitialized = true;
        CleanupGL();
        return;
    }

    mbShaderReady = true;
    mbGlInitialized = true;
    mbStaticDirty = true;
    mbMapDirty = true;
    mbTrajDirty = true;
    mbCamDirty = true;
}

void MapDrawer::resizeGL(int w, int h)
{
    const float safeW = static_cast<float>(std::max(1, w));
    const float safeH = static_cast<float>(std::max(1, h));
    const float aspect = safeW / safeH;

    mProjection.setToIdentity();
    mProjection.perspective(kPerspectiveFovDeg, aspect, kNearClipPlane, kFarClipPlane);
}

void MapDrawer::paintGL()
{
    if (!mbGlInitialized || !mbShaderReady)
    {
        return;
    }

    const qreal dpr = devicePixelRatioF();
    const int viewportW = std::max(1, static_cast<int>(std::lround(static_cast<qreal>(width()) * dpr)));
    const int viewportH = std::max(1, static_cast<int>(std::lround(static_cast<qreal>(height()) * dpr)));
    glViewport(0, 0, viewportW, viewportH);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (!mShader.bind())
    {
        if (!mbBindErrorLogged)
        {
            std::cerr << "[ERROR][MapDrawer] Failed to bind shader program: "
                      << mShader.log().toStdString() << std::endl;
            mbBindErrorLogged = true;
        }
        return;
    }
    mbBindErrorLogged = false;

    if (mbStaticDirty)
    {
        RebuildStaticGeometry();
        UploadBuffer(mGridVbo, mGridVao, mvGridVerts);
        UploadBuffer(mAxesVbo, mAxesVao, mvAxesVerts);
        mbStaticDirty = false;
    }
    if (mbMapDirty)
    {
        RebuildMapGeometry();
        UploadBuffer(mPointsVbo, mPointsVao, mvPointVerts);
        UploadBuffer(mKfVbo, mKfVao, mvKfVerts);
        mbMapDirty = false;
    }
    if (mbTrajDirty)
    {
        RebuildTrajectoryGeometry();
        UploadBuffer(mTrajVbo, mTrajVao, mvTrajVerts);
        mbTrajDirty = false;
    }
    if (mbCamDirty)
    {
        RebuildCurrentCameraGeometry();
        UploadBuffer(mCamVbo, mCamVao, mvCamVerts);
        mbCamDirty = false;
    }

    const QMatrix4x4 mvp = mProjection * ComputeViewMatrix();
    mShader.setUniformValue("uMVP", mvp);
    mShader.setUniformValue("uPointSize", mfPointSize);

    auto drawBuf = [this](QOpenGLVertexArrayObject& vao,
                          GLenum mode,
                          std::size_t count)
    {
        if (count == 0)
        {
            return;
        }
        vao.bind();
        glDrawArrays(mode, 0, static_cast<GLsizei>(count));
        vao.release();
    };

    // Core Profile 3.3 下多数驱动仅支持 1 px 线宽，此处通过 ClampLineWidth 自动回退
    glLineWidth(ClampLineWidth(kGridLineWidth));
    if (mbShowGrid)
    {
        drawBuf(mGridVao, GL_LINES, mvGridVerts.size());
    }
    if (mbShowAxes)
    {
        glLineWidth(ClampLineWidth(kAxesLineWidth));
        drawBuf(mAxesVao, GL_LINES, mvAxesVerts.size());
    }
    if (mbShowMapPoints)
    {
        drawBuf(mPointsVao, GL_POINTS, mvPointVerts.size());
    }
    if (mbShowKeyFrames)
    {
        glLineWidth(ClampLineWidth(kKeyFrameLineWidth));
        drawBuf(mKfVao, GL_LINES, mvKfVerts.size());
    }
    if (mbShowTrajectory)
    {
        glLineWidth(ClampLineWidth(kTrajectoryLineWidth));
        drawBuf(mTrajVao, GL_LINE_STRIP, mvTrajVerts.size());
    }
    glLineWidth(ClampLineWidth(kCameraLineWidth));
    drawBuf(mCamVao, GL_LINES, mvCamVerts.size());

    mShader.release();
}

void MapDrawer::UploadBuffer(QOpenGLBuffer& vbo,
                             QOpenGLVertexArrayObject& vao,
                             const std::vector<Vertex>& verts)
{
    vao.bind();
    if (!vbo.bind())
    {
        vao.release();
        return;
    }

    if (!verts.empty())
    {
        vbo.allocate(verts.data(),
                     static_cast<int>(verts.size() * sizeof(Vertex)));
    }
    else
    {
        vbo.allocate(nullptr, 0);
    }

    mShader.enableAttributeArray(0);
    mShader.setAttributeBuffer(0, GL_FLOAT, offsetof(Vertex, mfX), 3, sizeof(Vertex));
    mShader.enableAttributeArray(1);
    mShader.setAttributeBuffer(1, GL_FLOAT, offsetof(Vertex, mfR), 3, sizeof(Vertex));
    vbo.release();
    vao.release();
}

void MapDrawer::UpdateMapData(const std::shared_ptr<const std::vector<MapPointData>>& points,
                              const std::shared_ptr<const std::vector<KeyFrameData>>& keyFrames)
{
    mpMapPoints = points;
    mpKeyFrames = keyFrames;
    mbMapDirty = true;
    update();
}

void MapDrawer::UpdateTrajectory(const std::vector<Eigen::Vector3f>& trajectory)
{
    mvTrajectory = trajectory;
    mbTrajDirty = true;
    update();
}

void MapDrawer::UpdateCurrentPose(const Eigen::Matrix4f& Twc)
{
    if (!Twc.allFinite())
    {
        if (!mbInvalidPoseLogged)
        {
            std::cerr << "[WARN][MapDrawer] Ignoring non-finite camera pose Twc."
                      << std::endl;
            mbInvalidPoseLogged = true;
        }
        return;
    }
    mbInvalidPoseLogged = false;

    mCurrentTwc = Twc;
    mbCamDirty = true;

    if (mbFollowCamera)
    {
        const Eigen::Vector3f t = Twc.block<3, 1>(0, 3);
        const QVector3D goal(t.x(), t.y(), t.z());
        mTarget = mTarget * kFollowKeepRatio + goal * kFollowBlendRatio;
    }
    update();
}

void MapDrawer::ClearData()
{
    mpMapPoints.reset();
    mpKeyFrames.reset();
    mvTrajectory.clear();
    mCurrentTwc.setIdentity();
    mbInvalidPoseLogged = false;
    mbMapDirty = true;
    mbTrajDirty = true;
    mbCamDirty = true;
    update();
}

void MapDrawer::SetShowGrid(bool isVisible)       { mbShowGrid = isVisible; update(); }
void MapDrawer::SetShowAxes(bool isVisible)       { mbShowAxes = isVisible; update(); }
void MapDrawer::SetShowTrajectory(bool isVisible) { mbShowTrajectory = isVisible; update(); }
void MapDrawer::SetShowKeyFrames(bool isVisible)  { mbShowKeyFrames = isVisible; update(); }
void MapDrawer::SetShowMapPoints(bool isVisible)  { mbShowMapPoints = isVisible; update(); }

void MapDrawer::SetFollowCamera(bool enableFollow)
{
    if (mbFollowCamera == enableFollow)
    {
        return;
    }
    mbFollowCamera = enableFollow;
    emit FollowCameraChanged(mbFollowCamera);
    update();
}

void MapDrawer::SetZUpWorld(bool useZUp)
{
    mbZUpWorld = useZUp;
    mbStaticDirty = true;
    mbMapDirty = true;
    update();
}

void MapDrawer::SetPointSize(float sizePx)
{
    mfPointSize = std::clamp(sizePx, kMinPointSizePx, kMaxPointSizePx);
    update();
}

void MapDrawer::ApplyViewPreset(ViewPreset preset)
{
    const bool wasFollowing = mbFollowCamera;
    mbFollowCamera = false;

    switch (preset)
    {
        case ViewPreset::Top:
            mfYawDeg = 0.0f;
            mfPitchDeg = 88.0f;
            mfDistance = 18.0f;
            break;
        case ViewPreset::Front:
            mfYawDeg = -90.0f;
            mfPitchDeg = 5.0f;
            mfDistance = 14.0f;
            break;
        case ViewPreset::Side:
            mfYawDeg = 0.0f;
            mfPitchDeg = 5.0f;
            mfDistance = 14.0f;
            break;
        case ViewPreset::Perspective:
        default:
            mTarget = QVector3D(0.0f, 0.0f, mbZUpWorld ? 0.5f : 0.0f);
            mfYawDeg = -45.0f;
            mfPitchDeg = 32.0f;
            mfDistance = 14.0f;
            break;
    }

    if (wasFollowing)
    {
        emit FollowCameraChanged(false);
    }
    update();
}

void MapDrawer::RebuildStaticGeometry()
{
    mvGridVerts.clear();
    mvAxesVerts.clear();

    const Eigen::Vector3f gridColor(0.86f, 0.88f, 0.91f);
    const Eigen::Vector3f majorColor(0.72f, 0.76f, 0.82f);
    constexpr float kHalfSpan = static_cast<float>(kGridHalfCells);

    for (int i = -kGridHalfCells; i <= kGridHalfCells; ++i)
    {
        const float f = static_cast<float>(i);
        const Eigen::Vector3f col = (i % kGridMajorStep == 0) ? majorColor : gridColor;
        if (mbZUpWorld)
        {
            AppendLine(mvGridVerts, {f, -kHalfSpan, 0.0f}, {f, kHalfSpan, 0.0f}, col);
            AppendLine(mvGridVerts, {-kHalfSpan, f, 0.0f}, {kHalfSpan, f, 0.0f}, col);
        }
        else
        {
            AppendLine(mvGridVerts, {f, 0.0f, -kHalfSpan}, {f, 0.0f, kHalfSpan}, col);
            AppendLine(mvGridVerts, {-kHalfSpan, 0.0f, f}, {kHalfSpan, 0.0f, f}, col);
        }
    }

    AppendLine(mvAxesVerts, {0.0f, 0.0f, 0.0f}, {kWorldAxesLength, 0.0f, 0.0f}, {0.88f, 0.18f, 0.18f});
    AppendLine(mvAxesVerts, {0.0f, 0.0f, 0.0f}, {0.0f, kWorldAxesLength, 0.0f}, {0.12f, 0.65f, 0.22f});
    AppendLine(mvAxesVerts, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, kWorldAxesLength}, {0.14f, 0.40f, 0.88f});
}

void MapDrawer::RebuildMapGeometry()
{
    mvPointVerts.clear();
    if (mpMapPoints && !mpMapPoints->empty())
    {
        mvPointVerts.reserve(mpMapPoints->size());

        float minH = 1e9f;
        float maxH = -1e9f;
        for (const MapPointData& mp : *mpMapPoints)
        {
            if (!mp.mPos.allFinite())
            {
                continue;
            }
            const float h = mbZUpWorld ? mp.mPos.z() : -mp.mPos.y();
            minH = std::min(minH, h);
            maxH = std::max(maxH, h);
        }
        if (minH > maxH)
        {
            minH = 0.0f;
            maxH = 1.0f;
        }

        const Eigen::Vector3f refColor(0.88f, 0.12f, 0.16f);
        for (const MapPointData& mp : *mpMapPoints)
        {
            if (!mp.mPos.allFinite())
            {
                continue;
            }
            const Eigen::Vector3f c = mp.mbIsReference
                ? refColor
                : HeightColor(mbZUpWorld ? mp.mPos.z() : -mp.mPos.y(), minH, maxH);
            mvPointVerts.push_back({mp.mPos.x(), mp.mPos.y(), mp.mPos.z(),
                                    c.x(), c.y(), c.z()});
        }
    }

    mvKfVerts.clear();
    if (mFrustumConfig.IsValid() && mpKeyFrames && !mpKeyFrames->empty())
    {
        mvKfVerts.reserve(mpKeyFrames->size() * 16);
        for (const KeyFrameData& kf : *mpKeyFrames)
        {
            if (!kf.mTwc.allFinite())
            {
                continue;
            }
            const Eigen::Vector3f col = kf.mbIsCurrentMap
                ? Eigen::Vector3f(0.12f, 0.44f, 0.82f)
                : Eigen::Vector3f(0.55f, 0.59f, 0.65f);
            AppendFrustum(mvKfVerts, kf.mTwc, mFrustumConfig,
                          mFrustumConfig.mfKeyFrameSize, col);
        }
    }
}

void MapDrawer::RebuildTrajectoryGeometry()
{
    mvTrajVerts.clear();
    mvTrajVerts.reserve(mvTrajectory.size());
    for (const Eigen::Vector3f& p : mvTrajectory)
    {
        if (!p.allFinite())
        {
            continue;
        }
        mvTrajVerts.push_back({p.x(), p.y(), p.z(), 0.06f, 0.64f, 0.26f});
    }
}

void MapDrawer::RebuildCurrentCameraGeometry()
{
    mvCamVerts.clear();
    if (!mFrustumConfig.IsValid() || !mCurrentTwc.allFinite())
    {
        return;
    }

    AppendFrustum(mvCamVerts, mCurrentTwc, mFrustumConfig,
                  mFrustumConfig.mfCameraSize, {0.86f, 0.08f, 0.52f});

    const Eigen::Vector3f o = mCurrentTwc.block<3, 1>(0, 3);
    const Eigen::Matrix3f R = mCurrentTwc.block<3, 3>(0, 0);
    const float L = mFrustumConfig.mfCameraSize * kCameraAxesLengthScale;
    AppendLine(mvCamVerts, o, o + R.col(0) * L, {0.88f, 0.18f, 0.18f});
    AppendLine(mvCamVerts, o, o + R.col(1) * L, {0.12f, 0.65f, 0.22f});
    AppendLine(mvCamVerts, o, o + R.col(2) * L, {0.14f, 0.40f, 0.88f});
}

void MapDrawer::AppendLine(std::vector<Vertex>& out,
                           const Eigen::Vector3f& a,
                           const Eigen::Vector3f& b,
                           const Eigen::Vector3f& color)
{
    out.push_back({a.x(), a.y(), a.z(), color.x(), color.y(), color.z()});
    out.push_back({b.x(), b.y(), b.z(), color.x(), color.y(), color.z()});
}

void MapDrawer::AppendFrustum(std::vector<Vertex>& out,
                              const Eigen::Matrix4f& Twc,
                              const CameraFrustumConfig& config,
                              float depth,
                              const Eigen::Vector3f& color)
{
    const float xMin = -config.mfCx / config.mfFx * depth;
    const float xMax = (static_cast<float>(config.mnWidth) - config.mfCx) / config.mfFx * depth;
    const float yMin = -config.mfCy / config.mfFy * depth;
    const float yMax = (static_cast<float>(config.mnHeight) - config.mfCy) / config.mfFy * depth;

    const Eigen::Matrix3f R = Twc.block<3, 3>(0, 0);
    const Eigen::Vector3f t = Twc.block<3, 1>(0, 3);
    auto xf = [&](float x, float y, float z) -> Eigen::Vector3f
    {
        return R * Eigen::Vector3f(x, y, z) + t;
    };

    const Eigen::Vector3f o = t;
    const Eigen::Vector3f tl = xf(xMin, yMin, depth);
    const Eigen::Vector3f tr = xf(xMax, yMin, depth);
    const Eigen::Vector3f br = xf(xMax, yMax, depth);
    const Eigen::Vector3f bl = xf(xMin, yMax, depth);

    AppendLine(out, o, tl, color);
    AppendLine(out, o, tr, color);
    AppendLine(out, o, br, color);
    AppendLine(out, o, bl, color);
    AppendLine(out, tl, tr, color);
    AppendLine(out, tr, br, color);
    AppendLine(out, br, bl, color);
    AppendLine(out, bl, tl, color);
}

Eigen::Vector3f MapDrawer::HeightColor(float value, float minVal, float maxVal)
{
    const float span = std::max(kMinHeightSpan, maxVal - minVal);
    const float t = std::clamp((value - minVal) / span, 0.0f, 1.0f);
    if (t < 0.5f)
    {
        const float k = t * 2.0f;
        return {0.08f - 0.02f * k, 0.30f + 0.28f * k, 0.78f - 0.32f * k};
    }
    const float k = (t - 0.5f) * 2.0f;
    return {0.06f + 0.76f * k, 0.58f - 0.16f * k, 0.46f - 0.38f * k};
}

QMatrix4x4 MapDrawer::ComputeViewMatrix() const
{
    const float yaw = mfYawDeg * kDegToRad;
    const float pitch = mfPitchDeg * kDegToRad;

    QVector3D offset;
    QVector3D up;
    if (mbZUpWorld)
    {
        offset = QVector3D(
            mfDistance * std::cos(pitch) * std::cos(yaw),
            mfDistance * std::cos(pitch) * std::sin(yaw),
            mfDistance * std::sin(pitch));
        up = QVector3D(0.0f, 0.0f, 1.0f);
    }
    else
    {
        // OpenCV 视觉世界坐标系约定：Y 轴朝下
        offset = QVector3D(
            mfDistance * std::cos(pitch) * std::cos(yaw),
            -mfDistance * std::sin(pitch),
            mfDistance * std::cos(pitch) * std::sin(yaw));
        up = QVector3D(0.0f, -1.0f, 0.0f);
    }

    QMatrix4x4 view;
    view.lookAt(mTarget + offset, mTarget, up);
    return view;
}

float MapDrawer::ClampLineWidth(float width) const
{
    return std::clamp(width, 1.0f, mfMaxLineWidth);
}

void MapDrawer::mousePressEvent(QMouseEvent* event)
{
    mLastMousePos = GetMousePos(event);
}

void MapDrawer::mouseMoveEvent(QMouseEvent* event)
{
    const QPoint pos = GetMousePos(event);
    const QPoint delta = pos - mLastMousePos;
    mLastMousePos = pos;

    if (event->buttons() & Qt::LeftButton)
    {
        mfYawDeg -= static_cast<float>(delta.x()) * kOrbitSensitivityDegPerPx;
        mfPitchDeg = std::clamp(
            mfPitchDeg + static_cast<float>(delta.y()) * kOrbitSensitivityDegPerPx,
            kMinPitchDeg,
            kMaxPitchDeg);
        update();
    }
    else if (event->buttons() & (Qt::RightButton | Qt::MiddleButton))
    {
        const float panScale = mfDistance * kPanScaleFactor;
        const QMatrix4x4 view = ComputeViewMatrix();
        const QVector3D right(view(0, 0), view(0, 1), view(0, 2));
        const QVector3D up(view(1, 0), view(1, 1), view(1, 2));
        mTarget += (-right * static_cast<float>(delta.x()) +
                    up * static_cast<float>(delta.y())) * panScale;
        update();
    }
}

void MapDrawer::mouseDoubleClickEvent(QMouseEvent* event)
{
    (void)event;
    ApplyViewPreset(ViewPreset::Perspective);
}

void MapDrawer::wheelEvent(QWheelEvent* event)
{
    const float steps = static_cast<float>(event->angleDelta().y()) / kWheelDegreesPerStep;
    mfDistance = std::clamp(
        mfDistance * std::pow(kWheelZoomBase, steps),
        kMinDistance,
        kMaxDistance);
    update();
}