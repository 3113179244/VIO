#ifndef VIO_GEOMETRICCAMERA_H
#define VIO_GEOMETRICCAMERA_H

#include <Eigen/Core>

#include <cmath>
#include <stdexcept>
#include <vector>

/**
 * @brief 支持的相机模型类型。
 */
enum class CameraType
{
    Pinhole,
    KannalaBrandt8
};

/**
 * @brief 相机几何模型抽象基类，定义投影、反投影与内参访问接口。
 */
class GeometricCamera
{
public:
    /**
     * @brief 构造相机基类并检查图像分辨率合法性。
     * @param width 图像宽度，单位为像素（pixel），要求 > 0。
     * @param height 图像高度，单位为像素（pixel），要求 > 0。
     * @throws std::invalid_argument 当图像宽高非正时抛出。
     */
    GeometricCamera(int width, int height)
        : mnWidth(width), mnHeight(height)
    {
        if (width <= 0 || height <= 0)
        {
            throw std::invalid_argument(
                "[ERROR][GeometricCamera] Image width and height must be positive.");
        }
    }

    /**
     * @brief 虚析构函数，确保经由基类指针正确释放派生相机模型。
     */
    virtual ~GeometricCamera() = default;

    /**
     * @brief 将相机坐标系下的三维点投影到二维像素平面（纯数学计算）。
     * @param point 相机坐标系下的三维点，单位为米（m）。
     * @pre point 各分量有限且位于当前相机模型的有效视场内，由调用方负责前置检查。
     * @return 投影后的二维像素坐标（pixel）；若违反前置条件则返回 NaN 向量。
     */
    virtual Eigen::Vector2d Project(const Eigen::Vector3d& point) const = 0;

    /**
     * @brief 将二维像素坐标反投影为相机坐标系下的单位视线方向向量（纯数学计算）。
     * @param pixel 二维图像像素坐标（pixel）。
     * @pre pixel 各分量有限且位于当前相机模型的有效成像区域内，由调用方负责前置检查。
     * @return 相机坐标系下的单位视线方向向量（模长为 1，无量纲）；若违反前置条件则返回 NaN 向量。
     */
    virtual Eigen::Vector3d Unproject(const Eigen::Vector2d& pixel) const = 0;

    /**
     * @brief 计算投影函数对相机坐标系三维点的解析雅可比 J = d(u, v) / d(X, Y, Z)（纯数学计算）。
     * @param point 相机坐标系下的三维点，单位为米（m）。
     * @pre point 各分量有限且位于当前相机模型的有效视场内，由调用方负责前置检查。
     * @return 2x3 投影雅可比矩阵（pixel / m）；若违反前置条件则返回 NaN 矩阵。
     */
    virtual Eigen::Matrix<double, 2, 3> ProjectJacobian(
        const Eigen::Vector3d& point) const = 0;

    /**
     * @brief 判断像素坐标是否位于图像边界 [0, width) x [0, height) 内。
     * @param pixel 待检查的像素坐标（pixel）。
     * @return 坐标有限且在图像范围内时返回 true，否则返回 false。
     */
    bool IsInImage(const Eigen::Vector2d& pixel) const
    {
        if (!pixel.allFinite())
            return false;

        return pixel.x() >= 0.0 && pixel.x() < static_cast<double>(mnWidth) &&
               pixel.y() >= 0.0 && pixel.y() < static_cast<double>(mnHeight);
    }

    /**
     * @brief 判断像素坐标是否位于扣除边界裕量后的图像区域内。
     * @param pixel 待检查的像素坐标（pixel）。
     * @param margin 边界裕量（pixel），要求有限且 >= 0。
     * @return 坐标和裕量均有效且在收缩区域内时返回 true，否则返回 false。
     */
    bool IsInImage(const Eigen::Vector2d& pixel, double margin) const
    {
        if (!pixel.allFinite() || !std::isfinite(margin) || margin < 0.0)
            return false;

        return pixel.x() >= margin &&
               pixel.x() < static_cast<double>(mnWidth) - margin &&
               pixel.y() >= margin &&
               pixel.y() < static_cast<double>(mnHeight) - margin;
    }

    /**
     * @brief 获取当前相机模型类型。
     * @return CameraType 枚举值。
     */
    virtual CameraType GetType() const = 0;

    /**
     * @brief 获取相机内参及畸变参数列表。
     * @return 参数向量（具体顺序由派生类定义）。
     */
    virtual std::vector<double> GetParameters() const = 0;

    /**
     * @brief 获取 3x3 相机内参矩阵 K。
     * @return 内参矩阵 K（单位：pixel）。
     */
    virtual Eigen::Matrix3d ToK() const = 0;

    /**
     * @brief 获取图像宽度。
     * @return 图像宽度（pixel）。
     */
    int GetWidth() const { return mnWidth; }

    /**
     * @brief 获取图像高度。
     * @return 图像高度（pixel）。
     */
    int GetHeight() const { return mnHeight; }

private:
    int mnWidth = 0;
    int mnHeight = 0;
};

#endif  // VIO_GEOMETRICCAMERA_H