#ifndef GEOMETRICCAMERA_H
#define GEOMETRICCAMERA_H

#include <Eigen/Core>
#include <vector>

enum class CameraType
{
    PINHOLE,
    KANNALABRANDT8
};

class GeometricCamera
{
public:
    GeometricCamera(int width, int height)
        : mWidth(width), mHeight(height)
    {
    }

    virtual ~GeometricCamera() = default;

    // 三维点（相机坐标系）投影到二维像素坐标
    virtual bool project(
        const Eigen::Vector3d &point,
        Eigen::Vector2d &pixel) const = 0;

    // 二维像素坐标反投影为三维单位视线向量（相机坐标系）
    virtual bool unproject(
        const Eigen::Vector2d &pixel,
        Eigen::Vector3d &bearing) const = 0;

    // 投影雅可比 J = d(u, v) / d(X, Y, Z)
    virtual bool projectJacobian(
        const Eigen::Vector3d &point,
        Eigen::Matrix<double, 2, 3> &J) const = 0;

    // 判断像素是否在图像范围内 [0, width) x [0, height)
    bool isInImage(const Eigen::Vector2d &pixel) const
    {
        if (!pixel.allFinite())
            return false;

        return pixel.x() >= 0.0 && pixel.x() < static_cast<double>(mWidth) &&
               pixel.y() >= 0.0 && pixel.y() < static_cast<double>(mHeight);
    }

    // 带边界裕量的图像范围检查
    bool isInImage(const Eigen::Vector2d &pixel, double margin) const
    {
        if (!pixel.allFinite() || margin < 0.0)
            return false;

        return pixel.x() >= margin &&
               pixel.x() < static_cast<double>(mWidth) - margin &&
               pixel.y() >= margin &&
               pixel.y() < static_cast<double>(mHeight) - margin;
    }

    // 获取相机类型
    virtual CameraType getType() const = 0;

    // 获取内参列表
    virtual std::vector<double> getParameters() const = 0;

    // 获取内参矩阵 K
    virtual Eigen::Matrix3d toK() const = 0;

    int getWidth() const { return mWidth; }
    int getHeight() const { return mHeight; }

protected:
    int mWidth;
    int mHeight;
};

#endif // GEOMETRICCAMERA_H