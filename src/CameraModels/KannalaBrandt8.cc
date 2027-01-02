#include "CameraModels/KannalaBrandt8.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

static constexpr double kEpsilon = 1e-12;
static constexpr double kPi = 3.14159265358979323846;
static constexpr int kMonotonicCheckSamples = 100;
static constexpr int kMaxNewtonIterations = 50;
static constexpr double kNewtonTolerance = 1e-12;
static constexpr double kFinalThetaTolerance = 1e-9;
static constexpr double kMaxThetaDTolerance = 1e-10;

KannalaBrandt8::KannalaBrandt8(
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
    double maxTheta)
    : GeometricCamera(width, height),
      mFx(fx),
      mFy(fy),
      mCx(cx),
      mCy(cy),
      mK1(k1),
      mK2(k2),
      mK3(k3),
      mK4(k4),
      mMaxTheta(maxTheta)
{
    if (!std::isfinite(fx) ||
        !std::isfinite(fy) ||
        !std::isfinite(cx) ||
        !std::isfinite(cy) ||
        !std::isfinite(k1) ||
        !std::isfinite(k2) ||
        !std::isfinite(k3) ||
        !std::isfinite(k4) ||
        !std::isfinite(maxTheta))
    {
        throw std::invalid_argument(
            "[ERROR][KannalaBrandt8] Non-finite camera parameters.");
    }

    if (fx <= 0.0 || fy <= 0.0)
    {
        throw std::invalid_argument(
            "[ERROR][KannalaBrandt8] Focal lengths must be positive.");
    }

    if (maxTheta <= 0.0 || maxTheta > kPi)
    {
        throw std::invalid_argument(
            "[ERROR][KannalaBrandt8] maxTheta must be in (0, pi].");
    }

    // 采样检查畸变函数导数在 [0, maxTheta] 上为正，确保反投影有唯一解
    for (int i = 1; i <= kMonotonicCheckSamples; ++i)
    {
        const double t =
            maxTheta * static_cast<double>(i) / static_cast<double>(kMonotonicCheckSamples);
        const double t2 = t * t;
        const double t4 = t2 * t2;
        const double t6 = t4 * t2;
        const double t8 = t4 * t4;

        const double deriv = 1.0 +
                             3.0 * mK1 * t2 +
                             5.0 * mK2 * t4 +
                             7.0 * mK3 * t6 +
                             9.0 * mK4 * t8;

        if (!std::isfinite(deriv) || deriv <= 0.0)
        {
            throw std::invalid_argument(
                "[ERROR][KannalaBrandt8] Distortion polynomial is not monotonic within maxTheta.");
        }
    }
}

Eigen::Vector2d KannalaBrandt8::Project(const Eigen::Vector3d &point) const
{
    const Eigen::Vector2d invalidPixel =
        Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN());

    if (!point.allFinite())
        return invalidPixel;

    const double x = point.x();
    const double y = point.y();
    const double z = point.z();

    const double r = std::sqrt(x * x + y * y);
    const double norm = point.norm();

    if (!std::isfinite(norm) || norm < kEpsilon)
        return invalidPixel;

    // 光轴方向的特殊情况
    if (r < kEpsilon)
    {
        if (z > 0.0)
            return Eigen::Vector2d(mCx, mCy);

        // 负光轴没有唯一方位角
        return invalidPixel;
    }

    const double theta = std::atan2(r, z);
    if (theta > mMaxTheta)
        return invalidPixel;

    const double theta2 = theta * theta;
    const double theta3 = theta2 * theta;
    const double theta5 = theta3 * theta2;
    const double theta7 = theta5 * theta2;
    const double theta9 = theta7 * theta2;

    const double thetaD = theta +
                          mK1 * theta3 +
                          mK2 * theta5 +
                          mK3 * theta7 +
                          mK4 * theta9;

    const double scale = thetaD / r;
    const Eigen::Vector2d pixel(mFx * scale * x + mCx, mFy * scale * y + mCy);
    return pixel.allFinite() ? pixel : invalidPixel;
}

bool KannalaBrandt8::SolveTheta(double thetaD, double &theta) const
{
    if (!std::isfinite(thetaD) || thetaD < 0.0)
        return false;

    if (thetaD < kEpsilon)
    {
        theta = 0.0;
        return true;
    }

    auto distortion = [this](double t) -> double
    {
        const double t2 = t * t;
        const double t3 = t2 * t;
        const double t5 = t3 * t2;
        const double t7 = t5 * t2;
        const double t9 = t7 * t2;

        return t +
               mK1 * t3 +
               mK2 * t5 +
               mK3 * t7 +
               mK4 * t9;
    };

    auto derivative = [this](double t) -> double
    {
        const double t2 = t * t;
        const double t4 = t2 * t2;
        const double t6 = t4 * t2;
        const double t8 = t4 * t4;

        return 1.0 +
               3.0 * mK1 * t2 +
               5.0 * mK2 * t4 +
               7.0 * mK3 * t6 +
               9.0 * mK4 * t8;
    };

    const double maxDistortedTheta = distortion(mMaxTheta);
    if (!std::isfinite(maxDistortedTheta) ||
        maxDistortedTheta <= 0.0 ||
        thetaD > maxDistortedTheta + kMaxThetaDTolerance)
    {
        return false;
    }

    double lower = 0.0;
    double upper = mMaxTheta;
    double current = std::min(thetaD, mMaxTheta);

    for (int i = 0; i < kMaxNewtonIterations; ++i)
    {
        const double value = distortion(current);
        const double error = value - thetaD;

        if (!std::isfinite(error))
            return false;

        if (std::abs(error) < kNewtonTolerance)
        {
            theta = current;
            return true;
        }

        if (error > 0.0)
            upper = current;
        else
            lower = current;

        const double deriv = derivative(current);
        double next = std::numeric_limits<double>::quiet_NaN();

        if (std::isfinite(deriv) && deriv > kEpsilon)
            next = current - error / deriv;

        // 牛顿步越界时回退到二分法，保证收敛
        if (!std::isfinite(next) || next <= lower || next >= upper)
            next = 0.5 * (lower + upper);

        current = next;
    }

    const double finalError = distortion(current) - thetaD;
    if (!std::isfinite(finalError) || std::abs(finalError) > kFinalThetaTolerance)
        return false;

    theta = current;
    return true;
}

Eigen::Vector3d KannalaBrandt8::Unproject(const Eigen::Vector2d &pixel) const
{
    const Eigen::Vector3d invalidBearing =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

    if (!pixel.allFinite())
        return invalidBearing;

    const double xD = (pixel.x() - mCx) / mFx;
    const double yD = (pixel.y() - mCy) / mFy;
    const double rhoD = std::sqrt(xD * xD + yD * yD);

    // 图像主点处对应正光轴单位向量
    if (rhoD < kEpsilon)
        return Eigen::Vector3d(0.0, 0.0, 1.0);

    double theta = 0.0;
    if (!SolveTheta(rhoD, theta))
        return invalidBearing;

    const double sinTheta = std::sin(theta);
    const double cosTheta = std::cos(theta);
    const double invRhoD = 1.0 / rhoD;

    Eigen::Vector3d bearing(
        sinTheta * xD * invRhoD,
        sinTheta * yD * invRhoD,
        cosTheta);

    const double norm = bearing.norm();
    if (!std::isfinite(norm) || norm < kEpsilon)
        return invalidBearing;

    bearing /= norm;
    return bearing.allFinite() ? bearing : invalidBearing;
}

Eigen::Matrix<double, 2, 3> KannalaBrandt8::ProjectJacobian(
    const Eigen::Vector3d &point) const
{
    const Eigen::Matrix<double, 2, 3> invalidJacobian =
        Eigen::Matrix<double, 2, 3>::Constant(std::numeric_limits<double>::quiet_NaN());

    if (!point.allFinite())
        return invalidJacobian;

    const double x = point.x();
    const double y = point.y();
    const double z = point.z();

    const double r2 = x * x + y * y;
    const double r = std::sqrt(r2);
    const double norm2 = r2 + z * z;

    if (!std::isfinite(norm2) || norm2 < kEpsilon * kEpsilon)
        return invalidJacobian;

    Eigen::Matrix<double, 2, 3> jacobian = Eigen::Matrix<double, 2, 3>::Zero();

    // 光轴附近一阶近似退化为针孔雅可比
    if (r < kEpsilon)
    {
        if (z <= 0.0)
            return invalidJacobian;

        jacobian(0, 0) = mFx / z;
        jacobian(1, 1) = mFy / z;
        return jacobian.allFinite() ? jacobian : invalidJacobian;
    }

    const double theta = std::atan2(r, z);
    if (theta > mMaxTheta)
        return invalidJacobian;

    const double theta2 = theta * theta;
    const double theta4 = theta2 * theta2;
    const double theta6 = theta4 * theta2;
    const double theta8 = theta4 * theta4;

    const double thetaD = theta +
                          mK1 * theta * theta2 +
                          mK2 * theta * theta4 +
                          mK3 * theta * theta6 +
                          mK4 * theta * theta8;

    const double dThetaD = 1.0 +
                           3.0 * mK1 * theta2 +
                           5.0 * mK2 * theta4 +
                           7.0 * mK3 * theta6 +
                           9.0 * mK4 * theta8;

    if (!std::isfinite(dThetaD))
        return invalidJacobian;

    // d(theta_d)/dr 与 d(theta_d)/dz
    const double dThetaDDr = dThetaD * z / norm2;
    const double dThetaDDz = -dThetaD * r / norm2;

    const double invR2 = 1.0 / r2;
    const double invR3 = 1.0 / (r2 * r);

    jacobian(0, 0) = mFx * (dThetaDDr * x * x * invR2 + thetaD * y * y * invR3);
    jacobian(0, 1) = mFx * (dThetaDDr * x * y * invR2 - thetaD * x * y * invR3);
    jacobian(0, 2) = mFx * dThetaDDz * x / r;

    jacobian(1, 0) = mFy * (dThetaDDr * x * y * invR2 - thetaD * x * y * invR3);
    jacobian(1, 1) = mFy * (dThetaDDr * y * y * invR2 + thetaD * x * x * invR3);
    jacobian(1, 2) = mFy * dThetaDDz * y / r;

    return jacobian.allFinite() ? jacobian : invalidJacobian;
}

CameraType KannalaBrandt8::GetType() const
{
    return CameraType::KannalaBrandt8;
}

std::vector<double> KannalaBrandt8::GetParameters() const
{
    return {mFx, mFy, mCx, mCy, mK1, mK2, mK3, mK4};
}

Eigen::Matrix3d KannalaBrandt8::ToK() const
{
    Eigen::Matrix3d K;
    K << mFx, 0.0, mCx,
        0.0, mFy, mCy,
        0.0, 0.0, 1.0;
    return K;
}