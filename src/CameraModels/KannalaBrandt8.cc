#include "CameraModels/KannalaBrandt8.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

constexpr double kEpsilon = 1e-12;
constexpr double kPi = 3.14159265358979323846;

// ------------------------------------------------------------
// Constructor
// ------------------------------------------------------------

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
            "KannalaBrandt8: Invalid camera parameters.");
    }

    if (fx <= 0.0 || fy <= 0.0)
    {
        throw std::invalid_argument(
            "KannalaBrandt8: Focal length must be positive.");
    }

    if (width <= 0 || height <= 0)
    {
        throw std::invalid_argument(
            "KannalaBrandt8: Invalid image size.");
    }

    if (maxTheta <= 0.0 || maxTheta > kPi)
    {
        throw std::invalid_argument(
            "KannalaBrandt8: Invalid maximum viewing angle.");
    }

    // 检查畸变模型在 [0, maxTheta] 内是否单调递增，确保反投影有唯一解
    constexpr int kSamples = 100;
    for (int i = 1; i <= kSamples; ++i)
    {
        const double t = maxTheta * static_cast<double>(i) / static_cast<double>(kSamples);
        const double t2 = t * t;
        const double t4 = t2 * t2;
        const double t6 = t4 * t2;
        const double t8 = t4 * t4;

        const double deriv = 1.0
                           + 3.0 * mK1 * t2
                           + 5.0 * mK2 * t4
                           + 7.0 * mK3 * t6
                           + 9.0 * mK4 * t8;

        if (!std::isfinite(deriv) || deriv <= 0.0)
        {
            throw std::invalid_argument(
                "KannalaBrandt8: Distortion model is not monotonic within maxTheta.");
        }
    }
}

// ------------------------------------------------------------
// Project
//
// 3D camera coordinate -> 2D pixel coordinate
// r       = sqrt(X^2 + Y^2)
// theta   = atan2(r, Z)
// theta_d = theta + k1*theta^3 + k2*theta^5 + k3*theta^7 + k4*theta^9
// u = fx * theta_d * X/r + cx
// v = fy * theta_d * Y/r + cy
// ------------------------------------------------------------

bool KannalaBrandt8::project(
    const Eigen::Vector3d &point,
    Eigen::Vector2d &pixel) const
{
    if (!point.allFinite())
        return false;

    const double X = point.x();
    const double Y = point.y();
    const double Z = point.z();

    const double r = std::sqrt(X * X + Y * Y);
    const double norm = point.norm();

    if (!std::isfinite(norm) || norm < kEpsilon)
        return false;

    // 光轴方向的特殊情况
    if (r < kEpsilon)
    {
        if (Z > 0.0)
        {
            pixel.x() = mCx;
            pixel.y() = mCy;
            return true;
        }
        // 负光轴没有唯一的方位角
        return false;
    }

    const double theta = std::atan2(r, Z);
    if (theta > mMaxTheta)
        return false;

    const double theta2 = theta * theta;
    const double theta3 = theta2 * theta;
    const double theta5 = theta3 * theta2;
    const double theta7 = theta5 * theta2;
    const double theta9 = theta7 * theta2;

    const double thetaD =
        theta
        + mK1 * theta3
        + mK2 * theta5
        + mK3 * theta7
        + mK4 * theta9;

    const double scale = thetaD / r;
    pixel.x() = mFx * scale * X + mCx;
    pixel.y() = mFy * scale * Y + mCy;

    return pixel.allFinite();
}

// ------------------------------------------------------------
// Solve Theta
//
// 使用带区间保护的牛顿迭代法求解 theta
// ------------------------------------------------------------

bool KannalaBrandt8::solveTheta(
    double thetaD,
    double &theta) const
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

        return t
             + mK1 * t3
             + mK2 * t5
             + mK3 * t7
             + mK4 * t9;
    };

    auto derivative = [this](double t) -> double
    {
        const double t2 = t * t;
        const double t4 = t2 * t2;
        const double t6 = t4 * t2;
        const double t8 = t4 * t4;

        return 1.0
             + 3.0 * mK1 * t2
             + 5.0 * mK2 * t4
             + 7.0 * mK3 * t6
             + 9.0 * mK4 * t8;
    };

    const double maxDistortedTheta = distortion(mMaxTheta);
    if (!std::isfinite(maxDistortedTheta) ||
        maxDistortedTheta <= 0.0 ||
        thetaD > maxDistortedTheta + 1e-10)
    {
        return false;
    }

    double lower = 0.0;
    double upper = mMaxTheta;
    double current = std::min(thetaD, mMaxTheta);

    constexpr int kMaxIterations = 50;
    constexpr double kTolerance = 1e-12;

    for (int i = 0; i < kMaxIterations; ++i)
    {
        const double value = distortion(current);
        const double error = value - thetaD;

        if (!std::isfinite(error))
            return false;

        if (std::abs(error) < kTolerance)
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
        {
            next = current - error / deriv;
        }

        // 牛顿步越界时回退到二分法
        if (!std::isfinite(next) || next <= lower || next >= upper)
        {
            next = 0.5 * (lower + upper);
        }

        current = next;
    }

    const double finalError = distortion(current) - thetaD;
    if (!std::isfinite(finalError) || std::abs(finalError) > 1e-9)
        return false;

    theta = current;
    return true;
}

// ------------------------------------------------------------
// Unproject
//
// 2D pixel coordinate -> 3D unit bearing vector
// ------------------------------------------------------------

bool KannalaBrandt8::unproject(
    const Eigen::Vector2d &pixel,
    Eigen::Vector3d &bearing) const
{
    if (!pixel.allFinite())
        return false;

    const double xD = (pixel.x() - mCx) / mFx;
    const double yD = (pixel.y() - mCy) / mFy;
    const double rhoD = std::sqrt(xD * xD + yD * yD);

    // 图像中心特殊情况
    if (rhoD < kEpsilon)
    {
        bearing = Eigen::Vector3d(0.0, 0.0, 1.0);
        return true;
    }

    double theta = 0.0;
    if (!solveTheta(rhoD, theta))
        return false;

    const double sinTheta = std::sin(theta);
    const double cosTheta = std::cos(theta);
    const double invRhoD = 1.0 / rhoD;

    bearing.x() = sinTheta * xD * invRhoD;
    bearing.y() = sinTheta * yD * invRhoD;
    bearing.z() = cosTheta;

    const double norm = bearing.norm();
    if (!std::isfinite(norm) || norm < kEpsilon)
        return false;

    bearing.normalize();
    return bearing.allFinite();
}

// ------------------------------------------------------------
// Project Jacobian
//
// J = d(u, v) / d(X, Y, Z)
// ------------------------------------------------------------

bool KannalaBrandt8::projectJacobian(
    const Eigen::Vector3d &point,
    Eigen::Matrix<double, 2, 3> &J) const
{
    J.setZero();

    if (!point.allFinite())
        return false;

    const double X = point.x();
    const double Y = point.y();
    const double Z = point.z();

    const double r2 = X * X + Y * Y;
    const double r = std::sqrt(r2);
    const double norm2 = r2 + Z * Z;

    if (!std::isfinite(norm2) || norm2 < kEpsilon * kEpsilon)
        return false;

    // 光轴方向特殊情况
    if (r < kEpsilon)
    {
        if (Z <= 0.0)
            return false;

        J(0, 0) = mFx / Z;
        J(0, 1) = 0.0;
        J(0, 2) = 0.0;

        J(1, 0) = 0.0;
        J(1, 1) = mFy / Z;
        J(1, 2) = 0.0;

        return J.allFinite();
    }

    const double theta = std::atan2(r, Z);
    if (theta > mMaxTheta)
        return false;

    const double theta2 = theta * theta;
    const double theta4 = theta2 * theta2;
    const double theta6 = theta4 * theta2;
    const double theta8 = theta4 * theta4;

    const double thetaD =
        theta
        + mK1 * theta * theta2
        + mK2 * theta * theta4
        + mK3 * theta * theta6
        + mK4 * theta * theta8;

    const double dThetaD =
        1.0
        + 3.0 * mK1 * theta2
        + 5.0 * mK2 * theta4
        + 7.0 * mK3 * theta6
        + 9.0 * mK4 * theta8;

    if (!std::isfinite(dThetaD))
        return false;

    const double A = dThetaD * Z / norm2;
    const double B = -dThetaD * r / norm2;

    const double r3 = r2 * r;
    const double invR2 = 1.0 / r2;
    const double invR3 = 1.0 / r3;

    // 第一行：du / d(X, Y, Z)
    J(0, 0) = mFx * (A * X * X * invR2 + thetaD * Y * Y * invR3);
    J(0, 1) = mFx * (A * X * Y * invR2 - thetaD * X * Y * invR3);
    J(0, 2) = mFx * B * X / r;

    // 第二行：dv / d(X, Y, Z)
    J(1, 0) = mFy * (A * X * Y * invR2 - thetaD * X * Y * invR3);
    J(1, 1) = mFy * (A * Y * Y * invR2 + thetaD * X * X * invR3);
    J(1, 2) = mFy * B * Y / r;

    return J.allFinite();
}

// ------------------------------------------------------------
// Camera type
// ------------------------------------------------------------

CameraType KannalaBrandt8::getType() const
{
    return CameraType::KANNALABRANDT8;
}

// ------------------------------------------------------------
// Camera parameters: [fx, fy, cx, cy, k1, k2, k3, k4]
// ------------------------------------------------------------

std::vector<double> KannalaBrandt8::getParameters() const
{
    return {
        mFx,
        mFy,
        mCx,
        mCy,
        mK1,
        mK2,
        mK3,
        mK4
    };
}

// ------------------------------------------------------------
// Intrinsic matrix K
// ------------------------------------------------------------

Eigen::Matrix3d KannalaBrandt8::toK() const
{
    Eigen::Matrix3d K;
    K << mFx, 0.0, mCx,
         0.0, mFy, mCy,
         0.0, 0.0, 1.0;
    return K;
}