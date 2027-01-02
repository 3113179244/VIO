#ifndef VIO_KANNALABRANDT8_H
#define VIO_KANNALABRANDT8_H

#include "CameraModels/GeometricCamera.h"

/**
 * @brief Kannala-Brandt 8 参数鱼眼相机模型。
 *
 * 参数顺序为 [fx, fy, cx, cy, k1, k2, k3, k4]，投影模型为：
 *   r = sqrt(X^2 + Y^2), theta = atan2(r, Z)
 *   theta_d = theta + k1*theta^3 + k2*theta^5 + k3*theta^7 + k4*theta^9
 *   u = fx * theta_d * X / r + cx, v = fy * theta_d * Y / r + cy
 */
class KannalaBrandt8 : public GeometricCamera
{
public:
    // 默认最大入射角约 110 度（单位：rad）
    static constexpr double kDefaultMaxTheta = 1.9198621771937625;

    /**
     * @brief 构造 Kannala-Brandt8 鱼眼相机模型并校验参数与单调性。
     * @param fx x 方向焦距（pixel），要求 > 0。
     * @param fy y 方向焦距（pixel），要求 > 0。
     * @param cx 主点 x 坐标（pixel）。
     * @param cy 主点 y 坐标（pixel）。
     * @param k1 3 次项径向畸变系数（无量纲）。
     * @param k2 5 次项径向畸变系数（无量纲）。
     * @param k3 7 次项径向畸变系数（无量纲）。
     * @param k4 9 次项径向畸变系数（无量纲）。
     * @param width 图像宽度（pixel），要求 > 0。
     * @param height 图像高度（pixel），要求 > 0。
     * @param maxTheta 最大有效入射角（rad），要求位于 (0, pi]。
     * @throws std::invalid_argument 当参数非有限、焦距/尺寸非法或畸变多项式非单调时抛出。
     */
    KannalaBrandt8(
        double fx,
        double fy,
        double cx,
        double cy,
        double k1,
        double k2,
        double k3,
        double k4,
        int width,
        int height,
        double maxTheta = kDefaultMaxTheta);

    /**
     * @brief 默认析构函数。
     */
    ~KannalaBrandt8() override = default;

    /**
     * @brief 将相机坐标系下的三维点投影到鱼眼图像像素坐标（纯数学计算）。
     * @param point 相机坐标系下的三维点，单位为米（m）。
     * @pre point 各分量有限、非零向量，且入射角 theta = atan2(r, Z) <= mMaxTheta（支持超过 90 度视场）；
     *      若点在负光轴上（r -> 0 且 Z <= 0），因方位角不唯一视为无效。
     * @return 投影后的像素坐标（pixel）；违反前置条件时返回 NaN 向量。
     */
    Eigen::Vector2d Project(const Eigen::Vector3d &point) const override;

    /**
     * @brief 将鱼眼图像像素坐标反投影为单位视线方向向量（纯数学计算）。
     * @param pixel 图像像素坐标（pixel）。
     * @pre pixel 各分量有限且对应的畸变角位于 [0, theta_d(mMaxTheta)] 有效范围内。
     * @return 相机坐标系下的单位视线向量（模长为 1，无量纲）；违反前置条件时返回 NaN 向量。
     */
    Eigen::Vector3d Unproject(const Eigen::Vector2d &pixel) const override;

    /**
     * @brief 计算投影对相机坐标系三维点的解析雅可比 J = d(u, v) / d(X, Y, Z)（纯数学计算）。
     * @param point 相机坐标系下的三维点，单位为米（m）。
     * @pre point 各分量有限、非零向量且 theta <= mMaxTheta（r -> 0 时要求 Z > 0）。
     * @return 2x3 解析雅可比矩阵（pixel / m）；违反前置条件时返回 NaN 矩阵。
     */
    Eigen::Matrix<double, 2, 3> ProjectJacobian(
        const Eigen::Vector3d &point) const override;

    /**
     * @brief 获取相机模型类型。
     * @return CameraType::KannalaBrandt8。
     */
    CameraType GetType() const override;

    /**
     * @brief 获取完整相机参数列表。
     * @return 依次为 [fx, fy, cx, cy, k1, k2, k3, k4] 的参数向量。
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

    /**
     * @brief 获取畸变系数 k1（无量纲）。
     * @return k1 数值。
     */
    double GetK1() const { return mK1; }

    /**
     * @brief 获取畸变系数 k2（无量纲）。
     * @return k2 数值。
     */
    double GetK2() const { return mK2; }

    /**
     * @brief 获取畸变系数 k3（无量纲）。
     * @return k3 数值。
     */
    double GetK3() const { return mK3; }

    /**
     * @brief 获取畸变系数 k4（无量纲）。
     * @return k4 数值。
     */
    double GetK4() const { return mK4; }

    /**
     * @brief 获取最大有效入射角 mMaxTheta（rad）。
     * @return 最大入射角（rad）。
     */
    double GetMaxTheta() const { return mMaxTheta; }

private:
    /**
     * @brief 使用带区间保护的牛顿迭代法由畸变角 thetaD 求解入射角 theta。
     * @param thetaD 归一化畸变角（rad），要求有限且 >= 0。
     * @param theta 输出求解得到的入射角（rad）。
     * @return 迭代在容差内收敛时返回 true，否则返回 false。
     */
    bool SolveTheta(double thetaD, double &theta) const;

    double mFx = 0.0;
    double mFy = 0.0;
    double mCx = 0.0;
    double mCy = 0.0;

    double mK1 = 0.0;
    double mK2 = 0.0;
    double mK3 = 0.0;
    double mK4 = 0.0;

    double mMaxTheta = kDefaultMaxTheta;
};

#endif // VIO_KANNALABRANDT8_H