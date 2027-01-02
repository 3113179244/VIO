#ifndef VIO_MAPDRAWER_H
#define VIO_MAPDRAWER_H

#include "ViewerData.h"

#include <Eigen/Core>
#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPoint>
#include <QVector3D>

#include <memory>
#include <vector>

class QMouseEvent;
class QWheelEvent;

/**
 * @brief 基于 OpenGL 3.3 Core Profile 的三维地图、关键帧视锥与轨迹渲染控件。
 */
class MapDrawer : public QOpenGLWidget, protected QOpenGLFunctions_3_3_Core
{
    Q_OBJECT

public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * @brief 预设观察视角类型。
     */
    enum class ViewPreset
    {
        Perspective,
        Top,
        Front,
        Side
    };

    /**
     * @brief 构造三维地图渲染控件并保存相机视锥参数。
     * @param frustumConfig 相机视锥配置（含内参、图像尺寸及视锥深度，单位为 pixel 与 m）。
     * @param parent 父控件指针（可为空）。
     */
    explicit MapDrawer(const CameraFrustumConfig& frustumConfig,
                       QWidget* parent = nullptr);

    /**
     * @brief 析构渲染控件并在上下文有效时释放 GPU 资源。
     */
    ~MapDrawer() override;

    /**
     * @brief 更新地图点与关键帧数据（共享不可变容器引用，仅重建地图与关键帧 VBO）。
     * @param points 地图点集合指针（可为空，坐标位于世界系 W，单位：m）。
     * @param keyFrames 关键帧集合指针（可为空，位姿满足 p_w = Twc * p_c，平移单位：m）。
     */
    void UpdateMapData(const std::shared_ptr<const std::vector<MapPointData>>& points,
                       const std::shared_ptr<const std::vector<KeyFrameData>>& keyFrames);

    /**
     * @brief 更新相机轨迹折线数据（仅重建轨迹 VBO，不影响地图点与关键帧缓冲）。
     * @param trajectory 世界系 W 下的轨迹点列表（m）。
     */
    void UpdateTrajectory(const std::vector<Eigen::Vector3f>& trajectory);

    /**
     * @brief 更新当前相机位姿；包含非有限值时忽略本次更新并告警一次。
     * @param Twc 相机到世界的刚体变换矩阵，列向量右乘：p_w = Twc * p_c（平移单位：m）。
     */
    void UpdateCurrentPose(const Eigen::Matrix4f& Twc);

    /**
     * @brief 清空地图点、关键帧、轨迹及当前位姿显示数据。
     */
    void ClearData();

    /**
     * @brief 控制地面参考网格显示开关。
     * @param isVisible 为 true 时显示网格。
     */
    void SetShowGrid(bool isVisible);

    /**
     * @brief 控制世界坐标系三轴显示开关。
     * @param isVisible 为 true 时显示世界坐标轴。
     */
    void SetShowAxes(bool isVisible);

    /**
     * @brief 控制运动轨迹折线显示开关。
     * @param isVisible 为 true 时显示轨迹。
     */
    void SetShowTrajectory(bool isVisible);

    /**
     * @brief 控制关键帧视锥显示开关。
     * @param isVisible 为 true 时显示关键帧视锥。
     */
    void SetShowKeyFrames(bool isVisible);

    /**
     * @brief 控制三维地图点显示开关。
     * @param isVisible 为 true 时显示地图点。
     */
    void SetShowMapPoints(bool isVisible);

    /**
     * @brief 设置是否平滑跟随当前相机位置；状态变更时发射 FollowCameraChanged 信号。
     * @param enableFollow 为 true 时启用跟随。
     */
    void SetFollowCamera(bool enableFollow);

    /**
     * @brief 切换世界坐标系向上方向约定（Z-Up 或 OpenCV 视觉惯例 Y-Down）。
     * @param useZUp 为 true 时按 Z 轴朝上渲染网格与高度色；否则按 -Y 朝上渲染。
     */
    void SetZUpWorld(bool useZUp);

    /**
     * @brief 设置地图点渲染像素尺寸（限制在 [1.0, 12.0] px）。
     * @param sizePx 目标点尺寸（pixel）。
     */
    void SetPointSize(float sizePx);

    /**
     * @brief 切换至指定观察视角预设，并自动关闭相机跟随模式。
     * @param preset 预设视角枚举值。
     */
    void ApplyViewPreset(ViewPreset preset);

signals:
    /**
     * @brief 相机跟随状态发生变化时发出，用于同步外部 UI 复选框。
     * @param isEnabled 更新后的跟随状态。
     */
    void FollowCameraChanged(bool isEnabled);

protected:
    /**
     * @brief 初始化 OpenGL 3.3 Core 函数指针、着色器程序及 VAO/VBO 对象。
     */
    void initializeGL() override;

    /**
     * @brief 窗口尺寸变化时更新透视投影矩阵（保护零宽/零高边界）。
     * @param w 窗口逻辑宽度（pixel）。
     * @param h 窗口逻辑高度（pixel）。
     */
    void resizeGL(int w, int h) override;

    /**
     * @brief 按脏标记增量上传顶点缓冲并绘制全部可见图元。
     */
    void paintGL() override;

    /**
     * @brief 记录鼠标按下起点以供旋转或平移拖拽计算位移。
     * @param event 鼠标事件对象指针。
     */
    void mousePressEvent(QMouseEvent* event) override;

    /**
     * @brief 响应鼠标拖拽：左键旋转视角，右键/中键平移观察目标。
     * @param event 鼠标事件对象指针。
     */
    void mouseMoveEvent(QMouseEvent* event) override;

    /**
     * @brief 双击画布时复位到默认透视视角。
     * @param event 鼠标事件对象指针。
     */
    void mouseDoubleClickEvent(QMouseEvent* event) override;

    /**
     * @brief 响应鼠标滚轮缩放观察距离。
     * @param event 滚轮事件对象指针。
     */
    void wheelEvent(QWheelEvent* event) override;

private:
    /**
     * @brief 交错顶点格式（位置与 RGB 颜色），保持标准布局以兼容 offsetof。
     */
    struct Vertex
    {
        float mfX = 0.0f;
        float mfY = 0.0f;
        float mfZ = 0.0f;
        float mfR = 0.0f;
        float mfG = 0.0f;
        float mfB = 0.0f;
    };

    /**
     * @brief 安全释放 VAO、VBO 与着色器程序（响应 context 销毁及控件析构）。
     */
    void CleanupGL();

    /**
     * @brief 重建静态地面网格与世界坐标轴顶点缓冲数据。
     */
    void RebuildStaticGeometry();

    /**
     * @brief 重建地图点与关键帧视锥顶点缓冲数据。
     */
    void RebuildMapGeometry();

    /**
     * @brief 重建运动轨迹折线顶点缓冲数据。
     */
    void RebuildTrajectoryGeometry();

    /**
     * @brief 重建当前相机视锥与局部坐标轴顶点缓冲数据。
     */
    void RebuildCurrentCameraGeometry();

    /**
     * @brief 将 CPU 端顶点数组上传至对应 VBO 并绑定 VAO 顶点属性布局。
     * @param vbo 目标顶点缓冲对象引用。
     * @param vao 目标顶点数组对象引用。
     * @param verts 待上传的顶点列表。
     */
    void UploadBuffer(QOpenGLBuffer& vbo,
                      QOpenGLVertexArrayObject& vao,
                      const std::vector<Vertex>& verts);

    /**
     * @brief 向顶点数组追加一条单色线段（两个端点）。
     * @param out 目标顶点列表。
     * @param a 线段起点（m）。
     * @param b 线段终点（m）。
     * @param color 归一化 RGB 颜色 [0, 1]。
     */
    static void AppendLine(std::vector<Vertex>& out,
                           const Eigen::Vector3f& a,
                           const Eigen::Vector3f& b,
                           const Eigen::Vector3f& color);

    /**
     * @brief 按相机内参和深度在世界系 W 下生成相机视锥线框顶点。
     * @param out 目标顶点列表。
     * @param Twc 相机到世界的刚体变换矩阵，列向量右乘：p_w = Twc * p_c（平移单位：m）。
     * @param config 相机内参与图像尺寸配置。
     * @param depth 视锥成像面深度（m）。
     * @param color 归一化 RGB 颜色 [0, 1]。
     */
    static void AppendFrustum(std::vector<Vertex>& out,
                              const Eigen::Matrix4f& Twc,
                              const CameraFrustumConfig& config,
                              float depth,
                              const Eigen::Vector3f& color);

    /**
     * @brief 根据高度值在 [minVal, maxVal] 区间内线性映射蓝-绿-橙渐变色。
     * @param value 当前点高度值（m）。
     * @param minVal 高度下界（m）。
     * @param maxVal 高度上界（m）。
     * @return 归一化 RGB 颜色向量 [0, 1]。
     */
    static Eigen::Vector3f HeightColor(float value, float minVal, float maxVal);

    /**
     * @brief 由轨道相机球坐标参数计算当前视图矩阵。
     * @return 4x4 视图变换矩阵。
     */
    QMatrix4x4 ComputeViewMatrix() const;

    /**
     * @brief 将期望线宽裁剪至当前驱动支持的 GL_ALIASED_LINE_WIDTH_RANGE 范围内。
     * @param width 期望线宽（pixel）。
     * @return 裁剪后的安全线宽（pixel）。
     */
    float ClampLineWidth(float width) const;

    QOpenGLShaderProgram mShader;
    bool mbGlInitialized = false;
    bool mbShaderReady = false;
    bool mbBindErrorLogged = false;
    bool mbInvalidPoseLogged = false;
    float mfMaxLineWidth = 1.0f;

    QOpenGLVertexArrayObject mGridVao;
    QOpenGLVertexArrayObject mAxesVao;
    QOpenGLVertexArrayObject mPointsVao;
    QOpenGLVertexArrayObject mKfVao;
    QOpenGLVertexArrayObject mTrajVao;
    QOpenGLVertexArrayObject mCamVao;
    QOpenGLBuffer mGridVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer mAxesVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer mPointsVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer mKfVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer mTrajVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer mCamVbo{QOpenGLBuffer::VertexBuffer};

    std::vector<Vertex> mvGridVerts;
    std::vector<Vertex> mvAxesVerts;
    std::vector<Vertex> mvPointVerts;
    std::vector<Vertex> mvKfVerts;
    std::vector<Vertex> mvTrajVerts;
    std::vector<Vertex> mvCamVerts;

    bool mbStaticDirty = true;
    bool mbMapDirty = false;
    bool mbTrajDirty = false;
    bool mbCamDirty = true;

    std::shared_ptr<const std::vector<MapPointData>> mpMapPoints;
    std::shared_ptr<const std::vector<KeyFrameData>> mpKeyFrames;
    std::vector<Eigen::Vector3f> mvTrajectory;
    Eigen::Matrix4f mCurrentTwc = Eigen::Matrix4f::Identity();

    // 原版显示选项与默认参数
    bool mbShowGrid = true;
    bool mbShowAxes = false;
    bool mbShowTrajectory = true;
    bool mbShowKeyFrames = true;
    bool mbShowMapPoints = true;
    bool mbFollowCamera = false;
    bool mbZUpWorld = false;
    float mfPointSize = 3.0f;
    CameraFrustumConfig mFrustumConfig;

    // 原版轨道观察相机状态
    QMatrix4x4 mProjection;
    QVector3D mTarget{0.0f, 0.0f, 0.0f};
    float mfDistance = 14.0f;
    float mfYawDeg = -45.0f;
    float mfPitchDeg = 32.0f;
    QPoint mLastMousePos;
};

#endif  // VIO_MAPDRAWER_H