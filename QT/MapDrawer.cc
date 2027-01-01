#include "MapDrawer.h"

#include <QMouseEvent>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#ifndef GL_PROGRAM_POINT_SIZE
#define GL_PROGRAM_POINT_SIZE 0x8642
#endif

static constexpr float kDegToRad = 0.017453292519943295f;

static inline QPoint getMousePos(const QMouseEvent* event) {
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
    return event->position().toPoint();
#else
    return event->pos();
#endif
}

static const char* kVertexShaderSrc = R"(
#version 330 core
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

static const char* kFragmentShaderSrc = R"(
#version 330 core
in vec3 vColor;
out vec4 FragColor;
void main() {
    FragColor = vec4(vColor, 1.0);
}
)";

MapGLWidget::MapGLWidget(const CameraFrustumConfig& frustumConfig,
                         QWidget* parent)
    : QOpenGLWidget(parent),
      m_frustumConfig(frustumConfig) {
    setMinimumSize(640, 480);
    setFocusPolicy(Qt::StrongFocus);

    if (!m_frustumConfig.IsValid()) {
        std::cerr << "[MapGLWidget] Invalid CameraFrustumConfig, "
                     "frustum rendering disabled." << std::endl;
    }
}

MapGLWidget::~MapGLWidget() {
    if (!m_glInitialized) {
        return;
    }
    makeCurrent();
    m_gridVbo.destroy();   m_gridVao.destroy();
    m_axesVbo.destroy();   m_axesVao.destroy();
    m_pointsVbo.destroy(); m_pointsVao.destroy();
    m_kfVbo.destroy();     m_kfVao.destroy();
    m_trajVbo.destroy();   m_trajVao.destroy();
    m_camVbo.destroy();    m_camVao.destroy();
    doneCurrent();
}

void MapGLWidget::initializeGL() {
    initializeOpenGLFunctions();
    glClearColor(1.0f, 1.0f, 1.0f, 1.0f);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);

    GLfloat lineRange[2] = {1.0f, 1.0f};
    glGetFloatv(GL_ALIASED_LINE_WIDTH_RANGE, lineRange);
    m_maxLineWidth = std::max(1.0f, lineRange[1]);

    m_shader.addShaderFromSourceCode(QOpenGLShader::Vertex, kVertexShaderSrc);
    m_shader.addShaderFromSourceCode(QOpenGLShader::Fragment, kFragmentShaderSrc);
    m_shader.link();

    auto initPair = [](QOpenGLVertexArrayObject& vao,
                       QOpenGLBuffer& vbo,
                       QOpenGLBuffer::UsagePattern usage) {
        vao.create();
        vbo.create();
        vbo.setUsagePattern(usage);
    };

    initPair(m_gridVao,   m_gridVbo,   QOpenGLBuffer::StaticDraw);
    initPair(m_axesVao,   m_axesVbo,   QOpenGLBuffer::StaticDraw);
    initPair(m_pointsVao, m_pointsVbo, QOpenGLBuffer::DynamicDraw);
    initPair(m_kfVao,     m_kfVbo,     QOpenGLBuffer::DynamicDraw);
    initPair(m_trajVao,   m_trajVbo,   QOpenGLBuffer::DynamicDraw);
    initPair(m_camVao,    m_camVbo,    QOpenGLBuffer::DynamicDraw);

    m_glInitialized = true;
    m_staticDirty = true;
    m_dynamicDirty = true;
    m_camDirty = true;
}

void MapGLWidget::resizeGL(int w, int h) {
    const float aspect = static_cast<float>(w) /
                         static_cast<float>(std::max(1, h));
    m_projection.setToIdentity();
    m_projection.perspective(45.0f, aspect, 0.05f, 500.0f);
}

void MapGLWidget::paintGL() {
    if (!m_glInitialized) {
        return;
    }

    const qreal dpr = devicePixelRatioF();
    glViewport(0, 0,
               static_cast<int>(width() * dpr),
               static_cast<int>(height() * dpr));
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (!m_shader.bind()) {
        return;
    }

    if (m_staticDirty) {
        rebuildStaticGeometry();
        uploadBuffer(m_gridVbo, m_gridVao, m_gridVerts);
        uploadBuffer(m_axesVbo, m_axesVao, m_axesVerts);
        m_staticDirty = false;
    }
    if (m_dynamicDirty) {
        rebuildDynamicGeometry();
        uploadBuffer(m_pointsVbo, m_pointsVao, m_pointVerts);
        uploadBuffer(m_kfVbo, m_kfVao, m_kfVerts);
        uploadBuffer(m_trajVbo, m_trajVao, m_trajVerts);
        m_dynamicDirty = false;
    }
    if (m_camDirty) {
        rebuildCurrentCameraGeometry();
        uploadBuffer(m_camVbo, m_camVao, m_camVerts);
        m_camDirty = false;
    }

    const QMatrix4x4 mvp = m_projection * computeViewMatrix();
    m_shader.setUniformValue("uMVP", mvp);
    m_shader.setUniformValue("uPointSize", m_pointSize);

    auto drawBuf = [this](QOpenGLVertexArrayObject& vao,
                      GLenum mode,
                      size_t count) {
        if (count == 0) {
            return;
        }
        vao.bind();
        glDrawArrays(mode, 0, static_cast<GLsizei>(count));
        vao.release();
    };

    glLineWidth(clampLineWidth(1.0f));
    if (m_showGrid) {
        drawBuf(m_gridVao, GL_LINES, m_gridVerts.size());
    }
    if (m_showAxes) {
        glLineWidth(clampLineWidth(2.0f));
        drawBuf(m_axesVao, GL_LINES, m_axesVerts.size());
    }
    if (m_showMapPoints) {
        drawBuf(m_pointsVao, GL_POINTS, m_pointVerts.size());
    }
    if (m_showKeyFrames) {
        glLineWidth(clampLineWidth(1.0f));
        drawBuf(m_kfVao, GL_LINES, m_kfVerts.size());
    }
    if (m_showTrajectory) {
        glLineWidth(clampLineWidth(2.5f));
        drawBuf(m_trajVao, GL_LINE_STRIP, m_trajVerts.size());
    }
    glLineWidth(clampLineWidth(2.5f));
    drawBuf(m_camVao, GL_LINES, m_camVerts.size());

    m_shader.release();
}

void MapGLWidget::uploadBuffer(QOpenGLBuffer& vbo,
                               QOpenGLVertexArrayObject& vao,
                               const std::vector<Vertex>& verts) {
    vao.bind();
    vbo.bind();
    if (!verts.empty()) {
        vbo.allocate(verts.data(),
                     static_cast<int>(verts.size() * sizeof(Vertex)));
    } else {
        vbo.allocate(nullptr, 0);
    }
    m_shader.enableAttributeArray(0);
    m_shader.setAttributeBuffer(0, GL_FLOAT, offsetof(Vertex, x), 3, sizeof(Vertex));
    m_shader.enableAttributeArray(1);
    m_shader.setAttributeBuffer(1, GL_FLOAT, offsetof(Vertex, r), 3, sizeof(Vertex));
    vbo.release();
    vao.release();
}

void MapGLWidget::UpdateMapData(const std::vector<MapPointData>& points,
                                const std::vector<KeyFrameData>& keyFrames,
                                const std::vector<Eigen::Vector3f>& trajectory) {
    m_mapPoints = points;
    m_keyFrames = keyFrames;
    m_trajectory = trajectory;
    m_dynamicDirty = true;
    update();
}

void MapGLWidget::UpdateCurrentPose(const Eigen::Matrix4f& Twc) {
    m_currentTwc = Twc;
    m_camDirty = true;

    if (m_followCamera) {
        const Eigen::Vector3f t = Twc.block<3, 1>(0, 3);
        const QVector3D goal(t.x(), t.y(), t.z());
        m_target = m_target * 0.85f + goal * 0.15f;
    }
    update();
}

void MapGLWidget::ClearData() {
    m_mapPoints.clear();
    m_keyFrames.clear();
    m_trajectory.clear();
    m_currentTwc.setIdentity();
    m_dynamicDirty = true;
    m_camDirty = true;
    update();
}

void MapGLWidget::SetShowGrid(bool show)       { m_showGrid = show; update(); }
void MapGLWidget::SetShowAxes(bool show)       { m_showAxes = show; update(); }
void MapGLWidget::SetShowTrajectory(bool show) { m_showTrajectory = show; update(); }
void MapGLWidget::SetShowKeyFrames(bool show)  { m_showKeyFrames = show; update(); }
void MapGLWidget::SetShowMapPoints(bool show)  { m_showMapPoints = show; update(); }
void MapGLWidget::SetFollowCamera(bool follow) { m_followCamera = follow; update(); }

void MapGLWidget::SetZUpWorld(bool zUp) {
    m_zUpWorld = zUp;
    m_staticDirty = true;
    m_dynamicDirty = true;
    update();
}

void MapGLWidget::SetPointSize(float sizePx) {
    m_pointSize = std::clamp(sizePx, 1.0f, 12.0f);
    update();
}

void MapGLWidget::ApplyViewPreset(ViewPreset preset) {
    m_followCamera = false;
    switch (preset) {
        case ViewPreset::Top:
            m_yawDeg = 0.0f;
            m_pitchDeg = 88.0f;
            m_distance = 18.0f;
            break;
        case ViewPreset::Front:
            m_yawDeg = -90.0f;
            m_pitchDeg = 5.0f;
            m_distance = 14.0f;
            break;
        case ViewPreset::Side:
            m_yawDeg = 0.0f;
            m_pitchDeg = 5.0f;
            m_distance = 14.0f;
            break;
        case ViewPreset::Perspective:
        default:
            m_target = QVector3D(0.0f, 0.0f, m_zUpWorld ? 0.5f : 0.0f);
            m_yawDeg = -45.0f;
            m_pitchDeg = 32.0f;
            m_distance = 14.0f;
            break;
    }
    update();
}

void MapGLWidget::rebuildStaticGeometry() {
    m_gridVerts.clear();
    m_axesVerts.clear();

    const Eigen::Vector3f gridColor(0.86f, 0.88f, 0.91f);
    const Eigen::Vector3f majorColor(0.72f, 0.76f, 0.82f);
    constexpr int kHalfCells = 15;

    for (int i = -kHalfCells; i <= kHalfCells; ++i) {
        const float f = static_cast<float>(i);
        const Eigen::Vector3f col = (i % 5 == 0) ? majorColor : gridColor;
        if (m_zUpWorld) {
            appendLine(m_gridVerts, {f, -kHalfCells, 0.0f}, {f, kHalfCells, 0.0f}, col);
            appendLine(m_gridVerts, {-kHalfCells, f, 0.0f}, {kHalfCells, f, 0.0f}, col);
        } else {
            appendLine(m_gridVerts, {f, 0.0f, -kHalfCells}, {f, 0.0f, kHalfCells}, col);
            appendLine(m_gridVerts, {-kHalfCells, 0.0f, f}, {kHalfCells, 0.0f, f}, col);
        }
    }

    appendLine(m_axesVerts, {0, 0, 0}, {1.2f, 0, 0}, {0.88f, 0.18f, 0.18f});
    appendLine(m_axesVerts, {0, 0, 0}, {0, 1.2f, 0}, {0.12f, 0.65f, 0.22f});
    appendLine(m_axesVerts, {0, 0, 0}, {0, 0, 1.2f}, {0.14f, 0.40f, 0.88f});
}

void MapGLWidget::rebuildDynamicGeometry() {
    m_pointVerts.clear();
    m_pointVerts.reserve(m_mapPoints.size());

    float minH = 1e9f;
    float maxH = -1e9f;
    for (const auto& mp : m_mapPoints) {
        const float h = m_zUpWorld ? mp.pos.z() : -mp.pos.y();
        minH = std::min(minH, h);
        maxH = std::max(maxH, h);
    }
    if (minH > maxH) {
        minH = 0.0f;
        maxH = 1.0f;
    }

    const Eigen::Vector3f refColor(0.88f, 0.12f, 0.16f);
    for (const auto& mp : m_mapPoints) {
        const Eigen::Vector3f c = mp.isReference
            ? refColor
            : heightColor(m_zUpWorld ? mp.pos.z() : -mp.pos.y(), minH, maxH);
        m_pointVerts.push_back({mp.pos.x(), mp.pos.y(), mp.pos.z(),
                                c.x(), c.y(), c.z()});
    }

    m_kfVerts.clear();
    if (m_frustumConfig.IsValid()) {
        m_kfVerts.reserve(m_keyFrames.size() * 16);
        for (const auto& kf : m_keyFrames) {
            const Eigen::Vector3f col = kf.isCurrentMap
                ? Eigen::Vector3f(0.12f, 0.44f, 0.82f)
                : Eigen::Vector3f(0.55f, 0.59f, 0.65f);
            appendFrustum(m_kfVerts, kf.Twc, m_frustumConfig,
                          m_frustumConfig.keyFrameSize, col);
        }
    }

    m_trajVerts.clear();
    m_trajVerts.reserve(m_trajectory.size());
    for (const auto& p : m_trajectory) {
        m_trajVerts.push_back({p.x(), p.y(), p.z(), 0.06f, 0.64f, 0.26f});
    }
}

void MapGLWidget::rebuildCurrentCameraGeometry() {
    m_camVerts.clear();
    if (!m_frustumConfig.IsValid()) {
        return;
    }

    appendFrustum(m_camVerts, m_currentTwc, m_frustumConfig,
                  m_frustumConfig.cameraSize, {0.86f, 0.08f, 0.52f});

    const Eigen::Vector3f o = m_currentTwc.block<3, 1>(0, 3);
    const Eigen::Matrix3f R = m_currentTwc.block<3, 3>(0, 0);
    const float L = m_frustumConfig.cameraSize * 1.5f;
    appendLine(m_camVerts, o, o + R.col(0) * L, {0.88f, 0.18f, 0.18f});
    appendLine(m_camVerts, o, o + R.col(1) * L, {0.12f, 0.65f, 0.22f});
    appendLine(m_camVerts, o, o + R.col(2) * L, {0.14f, 0.40f, 0.88f});
}

void MapGLWidget::appendLine(std::vector<Vertex>& out,
                             const Eigen::Vector3f& a,
                             const Eigen::Vector3f& b,
                             const Eigen::Vector3f& color) {
    out.push_back({a.x(), a.y(), a.z(), color.x(), color.y(), color.z()});
    out.push_back({b.x(), b.y(), b.z(), color.x(), color.y(), color.z()});
}

void MapGLWidget::appendFrustum(std::vector<Vertex>& out,
                                const Eigen::Matrix4f& Twc,
                                const CameraFrustumConfig& config,
                                float depth,
                                const Eigen::Vector3f& color) {
    const float xMin = -config.cx / config.fx * depth;
    const float xMax = (static_cast<float>(config.width) - config.cx) / config.fx * depth;
    const float yMin = -config.cy / config.fy * depth;
    const float yMax = (static_cast<float>(config.height) - config.cy) / config.fy * depth;

    const Eigen::Matrix3f R = Twc.block<3, 3>(0, 0);
    const Eigen::Vector3f t = Twc.block<3, 1>(0, 3);
    auto xf = [&](float x, float y, float z) -> Eigen::Vector3f {
        return R * Eigen::Vector3f(x, y, z) + t;
    };

    const Eigen::Vector3f o = t;
    const Eigen::Vector3f tl = xf(xMin, yMin, depth);
    const Eigen::Vector3f tr = xf(xMax, yMin, depth);
    const Eigen::Vector3f br = xf(xMax, yMax, depth);
    const Eigen::Vector3f bl = xf(xMin, yMax, depth);

    appendLine(out, o, tl, color);
    appendLine(out, o, tr, color);
    appendLine(out, o, br, color);
    appendLine(out, o, bl, color);
    appendLine(out, tl, tr, color);
    appendLine(out, tr, br, color);
    appendLine(out, br, bl, color);
    appendLine(out, bl, tl, color);
}

Eigen::Vector3f MapGLWidget::heightColor(float value, float minVal, float maxVal) {
    const float span = std::max(1e-3f, maxVal - minVal);
    const float t = std::clamp((value - minVal) / span, 0.0f, 1.0f);
    if (t < 0.5f) {
        const float k = t * 2.0f;
        return {0.08f - 0.02f * k, 0.30f + 0.28f * k, 0.78f - 0.32f * k};
    }
    const float k = (t - 0.5f) * 2.0f;
    return {0.06f + 0.76f * k, 0.58f - 0.16f * k, 0.46f - 0.38f * k};
}

QMatrix4x4 MapGLWidget::computeViewMatrix() const {
    const float yaw = m_yawDeg * kDegToRad;
    const float pitch = m_pitchDeg * kDegToRad;

    QVector3D offset;
    QVector3D up;
    if (m_zUpWorld) {
        offset = QVector3D(
            m_distance * std::cos(pitch) * std::cos(yaw),
            m_distance * std::cos(pitch) * std::sin(yaw),
            m_distance * std::sin(pitch));
        up = QVector3D(0.0f, 0.0f, 1.0f);
    } else {
        // OpenCV 视觉世界坐标系: Y 朝下
        offset = QVector3D(
            m_distance * std::cos(pitch) * std::cos(yaw),
            -m_distance * std::sin(pitch),
            m_distance * std::cos(pitch) * std::sin(yaw));
        up = QVector3D(0.0f, -1.0f, 0.0f);
    }

    QMatrix4x4 view;
    view.lookAt(m_target + offset, m_target, up);
    return view;
}

float MapGLWidget::clampLineWidth(float width) const {
    return std::clamp(width, 1.0f, m_maxLineWidth);
}

void MapGLWidget::mousePressEvent(QMouseEvent* event) {
    m_lastMousePos = getMousePos(event);
}

void MapGLWidget::mouseMoveEvent(QMouseEvent* event) {
    const QPoint pos = getMousePos(event);
    const QPoint delta = pos - m_lastMousePos;
    m_lastMousePos = pos;

    if (event->buttons() & Qt::LeftButton) {
        m_yawDeg -= delta.x() * 0.4f;
        m_pitchDeg = std::clamp(m_pitchDeg + delta.y() * 0.4f, -89.0f, 89.0f);
        update();
    } else if (event->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
        const float panScale = m_distance * 0.0018f;
        const QMatrix4x4 view = computeViewMatrix();
        const QVector3D right(view(0, 0), view(0, 1), view(0, 2));
        const QVector3D up(view(1, 0), view(1, 1), view(1, 2));
        m_target += (-right * delta.x() + up * delta.y()) * panScale;
        update();
    }
}

void MapGLWidget::mouseDoubleClickEvent(QMouseEvent*) {
    ApplyViewPreset(ViewPreset::Perspective);
}

void MapGLWidget::wheelEvent(QWheelEvent* event) {
    const float steps = static_cast<float>(event->angleDelta().y()) / 120.0f;
    m_distance = std::clamp(m_distance * std::pow(0.88f, steps), 0.5f, 200.0f);
    update();
}
