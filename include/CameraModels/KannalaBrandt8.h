#ifndef KANNALABRANDT8_H
#define KANNALABRANDT8_H

#include "CameraModels/GeometricCamera.h"

class KannalaBrandt8 : public GeometricCamera
{
public:
    // 默认最大入射角约 110 度 (rad)
    static constexpr double kDefaultMaxTheta = 1.9198621771937625;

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

    ~KannalaBrandt8() override = default;

    bool project(
        const Eigen::Vector3d &point,
        Eigen::Vector2d &pixel) const override;

    bool unproject(
        const Eigen::Vector2d &pixel,
        Eigen::Vector3d &bearing) const override;

    bool projectJacobian(
        const Eigen::Vector3d &point,
        Eigen::Matrix<double, 2, 3> &J) const override;

    CameraType getType() const override;

    std::vector<double> getParameters() const override;

    Eigen::Matrix3d toK() const override;

    double fx() const { return mFx; }
    double fy() const { return mFy; }
    double cx() const { return mCx; }
    double cy() const { return mCy; }

    double k1() const { return mK1; }
    double k2() const { return mK2; }
    double k3() const { return mK3; }
    double k4() const { return mK4; }

    double maxTheta() const { return mMaxTheta; }

private:
    // Kannala-Brandt8 角度反畸变：由 thetaD 求解 theta
    bool solveTheta(
        double thetaD,
        double &theta) const;

private:
    double mFx;
    double mFy;
    double mCx;
    double mCy;

    double mK1;
    double mK2;
    double mK3;
    double mK4;

    double mMaxTheta;
};

#endif // KANNALABRANDT8_H