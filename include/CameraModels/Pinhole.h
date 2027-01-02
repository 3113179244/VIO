#ifndef VIO_PINHOLE_H
#define VIO_PINHOLE_H

#include "CameraModels/GeometricCamera.h"

/**
 * @brief 无畸变针孔相机模型（参数顺序：[fx, fy, cx, cy]）。
 */
class Pinhole : public GeometricCamera
{
public:
    /**
     * @brief 构造针孔相机模型并校验内参与分辨率。
     * @param fx x 方向焦距（pixel），要求 > 0。
     * @param fy y 方向焦距（pixel），要求 > 0。
     * @param cx 主点 x 坐标（pixel）。
     * @param cy 主点 y 坐标（pixel）。
     * @param width 图像宽度（pixel），要求 > 0。
     * @param height 图像高度（pixel），要求 > 0。
     * @throws std::invalid_argument 当参数非有限、焦距或分辨率非正时抛出。
     */
    Pinhole(
        double fx,
        double fy,
        double cx,
        double cy,
        int width,
        int height);

    /**
     * @brief 默认析构函数。
     */
    ~Pinhole() override = default;

    /**
     * @brief 将相机坐标系三维点投影到图像平面：u = fx*X/Z + cx, v = fy*Y/Z + cy（纯数学计算）。
     * @param point 相机坐标系下的三维点，单位为米（m）。
     * @pre point 各分量有限且 point.z() > 0，由调用方负责前置检查。
     * @return 投影后的像素坐标（pixel）；违反前置条件时返回 NaN 向量。
     */
    Eigen::Vector2d Project(const Eigen::Vector3d& point) const override;

    /**
     * @brief 将像素坐标反投影为单位视线向量：normalize([(u-cx)/fx, (v-cy)/fy, 1])（纯数学计算）。
     * @param pixel 图像像素坐标（pixel）。
     * @pre pixel 各分量有限，由调用方负责前置检查。
     * @return 相机坐标系下的单位视线向量（模长为 1，无量纲）；违反前置条件时返回 NaN 向量。
     */
    Eigen::Vector3d Unproject(const Eigen::Vector2d& pixel) const override;

    /**
     * @brief 计算针孔投影雅可比 J = d(u, v) / d(X, Y, Z)（纯数学计算）。
     * @param point 相机坐标系下的三维点，单位为米（m）。
     * @pre point 各分量有限且 point.z() > 0，由调用方负责前置检查。
     * @return 2x3 解析雅可比矩阵（pixel / m）；违反前置条件时返回 NaN 矩阵。
     */
    Eigen::Matrix<double, 2, 3> ProjectJacobian(
        const Eigen::Vector3d& point) const override;

    /**
     * @brief 获取相机模型类型。
     * @return CameraType::Pinhole。
     */
    CameraType GetType() const override;

    /**
     * @brief 获取相机内参列表。
     * @return 依次为 [fx, fy, cx, cy] 的参数向量。
     */
    std::vector<double> GetParameters() const override;

    /**
     * @brief 获取 3x3 相机内参矩阵 K。
     * @return 内参矩阵 K（pixel）。
     */
    Eigen::Matrix3d ToK() const override;

    /**
     * @brief 获取 x 方向焦距 fx（pixel）。
     * @return fx 数值。
     */
    double GetFx() const { return mFx; }

    /**
     * @brief 获取 y 方向焦距 fy（pixel）。
     * @return fy 数值。
     */
    double GetFy() const { return mFy; }

    /**
     * @brief 获取主点 x 坐标 cx（pixel）。
     * @return cx 数值。
     */
    double GetCx() const { return mCx; }

    /**
     * @brief 获取主点 y 坐标 cy（pixel）。
     * @return cy 数值。
     */
    double GetCy() const { return mCy; }

private:
    double mFx = 0.0;
    double mFy = 0.0;
    double mCx = 0.0;
    double mCy = 0.0;
};

#endif  // VIO_PINHOLE_H