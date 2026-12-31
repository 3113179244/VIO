#pragma once

#include <vector>

#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPoint>
#include <QVector3D>

#include "VisualDataBridge.h"

namespace vio_ui
{

    class MapGLWidget : public QOpenGLWidget, protected QOpenGLFunctions
    {
        Q_OBJECT
    public:
        enum class ViewPreset
        {
            Perspective,
            Top,
            Front,
            Side
        };

        explicit MapGLWidget(QWidget *parent = nullptr);
        ~MapGLWidget() override;

        void UpdateMapData(const std::vector<MapPointData> &points,
                           const std::vector<KeyFrameData> &keyFrames,
                           const std::vector<Eigen::Vector3f> &trajectory);
        void UpdateCurrentPose(const Eigen::Matrix4f &Twc);
        void ClearData();

        void SetShowGrid(bool show);
        void SetShowAxes(bool show);
        void SetShowTrajectory(bool show);
        void SetShowKeyFrames(bool show);
        void SetShowMapPoints(bool show);
        void SetFollowCamera(bool follow);
        void SetZUpWorld(bool zUp);
        void SetPointSize(float sizePx);
        void SetFrustumScale(float scale);
        void ApplyViewPreset(ViewPreset preset);

    protected:
        void initializeGL() override;
        void resizeGL(int w, int h) override;
        void paintGL() override;

        void mousePressEvent(QMouseEvent *event) override;
        void mouseMoveEvent(QMouseEvent *event) override;
        void mouseDoubleClickEvent(QMouseEvent *event) override;
        void wheelEvent(QWheelEvent *event) override;

    private:
        struct Vertex
        {
            float x, y, z;
            float r, g, b;
        };

        void rebuildStaticGeometry();
        void rebuildDynamicGeometry();
        void rebuildCurrentCameraGeometry();
        void uploadBuffer(QOpenGLBuffer &vbo,
                          QOpenGLVertexArrayObject &vao,
                          const std::vector<Vertex> &verts);

        static void appendLine(std::vector<Vertex> &out,
                               const Eigen::Vector3f &a,
                               const Eigen::Vector3f &b,
                               const Eigen::Vector3f &color);
        static void appendFrustum(std::vector<Vertex> &out,
                                  const Eigen::Matrix4f &Twc,
                                  float scale,
                                  const Eigen::Vector3f &color);
        static Eigen::Vector3f heightColor(float value, float minVal, float maxVal);
        QMatrix4x4 computeViewMatrix() const;
        float clampLineWidth(float width) const;

        QOpenGLShaderProgram m_shader;
        bool m_glInitialized = false;
        float m_maxLineWidth = 1.0f;

        QOpenGLVertexArrayObject m_gridVao, m_axesVao, m_pointsVao;
        QOpenGLVertexArrayObject m_kfVao, m_trajVao, m_camVao;
        QOpenGLBuffer m_gridVbo{QOpenGLBuffer::VertexBuffer};
        QOpenGLBuffer m_axesVbo{QOpenGLBuffer::VertexBuffer};
        QOpenGLBuffer m_pointsVbo{QOpenGLBuffer::VertexBuffer};
        QOpenGLBuffer m_kfVbo{QOpenGLBuffer::VertexBuffer};
        QOpenGLBuffer m_trajVbo{QOpenGLBuffer::VertexBuffer};
        QOpenGLBuffer m_camVbo{QOpenGLBuffer::VertexBuffer};

        std::vector<Vertex> m_gridVerts;
        std::vector<Vertex> m_axesVerts;
        std::vector<Vertex> m_pointVerts;
        std::vector<Vertex> m_kfVerts;
        std::vector<Vertex> m_trajVerts;
        std::vector<Vertex> m_camVerts;

        bool m_staticDirty = true;
        bool m_dynamicDirty = false;
        bool m_camDirty = true;

        std::vector<MapPointData> m_mapPoints;
        std::vector<KeyFrameData> m_keyFrames;
        std::vector<Eigen::Vector3f> m_trajectory;
        Eigen::Matrix4f m_currentTwc = Eigen::Matrix4f::Identity();

        // Display options
        bool m_showGrid = true;
        bool m_showAxes = false;
        bool m_showTrajectory = true;
        bool m_showKeyFrames = true;
        bool m_showMapPoints = true;
        bool m_followCamera = false;
        bool m_zUpWorld = false;
        float m_pointSize = 3.0f;
        float m_frustumScale = 0.25f;

        // Orbit camera state
        QMatrix4x4 m_projection;
        QVector3D m_target{0.0f, 0.0f, 0.0f};

        float m_distance = 14.0f;
        float m_yawDeg = -45.0f;
        float m_pitchDeg = 32.0f;
        QPoint m_lastMousePos;
    };

} // namespace vio_ui