#include "CameraModels/Pinhole.h"

#include <cmath>
#include <stdexcept>

constexpr double kEpsilon = 1e-12;
constexpr double kMinDepth = 1e-9;

// ------------------------------------------------------------
// Constructor
// ------------------------------------------------------------

Pinhole::Pinhole(
    double fx,
    double fy,
    double cx,
    double cy,
    int width,
    int height)
    : GeometricCamera(width, height),
      mFx(fx),
      mFy(fy),
      mCx(cx),
      mCy(cy)
{
    if (!std::isfinite(fx) || !std::isfinite(fy) ||
        !std::isfinite(cx) || !std::isfinite(cy))
    {
        throw std::invalid_argument(
            "Pinhole: Invalid camera parameters.");
    }

    if (fx <= 0.0 || fy <= 0.0)
    {
        throw std::invalid_argument(
            "Pinhole: Focal length must be positive.");
    }

    if (width <= 0 || height <= 0)
    {
        throw std::invalid_argument(
            "Pinhole: Invalid image size.");
    }
}

// ------------------------------------------------------------
// Project
//
// 3D camera coordinate -> 2D pixel coordinate
// u = fx * X / Z + cx
// v = fy * Y / Z + cy
// ------------------------------------------------------------

bool Pinhole::project(
    const Eigen::Vector3d &point,
    Eigen::Vector2d &pixel) const
{
    if (!point.allFinite())
        return false;

    const double X = point.x();
    const double Y = point.y();
    const double Z = point.z();

    // 针孔模型要求 Z > 0
    if (Z <= kMinDepth)
        return false;

    pixel.x() = mFx * X / Z + mCx;
    pixel.y() = mFy * Y / Z + mCy;

    return pixel.allFinite();
}

// ------------------------------------------------------------
// Unproject
//
// 2D pixel coordinate -> 3D unit bearing vector
// x = (u - cx) / fx
// y = (v - cy) / fy
// bearing = normalize([x, y, 1])
// ------------------------------------------------------------

bool Pinhole::unproject(
    const Eigen::Vector2d &pixel,
    Eigen::Vector3d &bearing) const
{
    if (!pixel.allFinite())
        return false;

    const double x = (pixel.x() - mCx) / mFx;
    const double y = (pixel.y() - mCy) / mFy;

    Eigen::Vector3d direction(x, y, 1.0);
    const double norm = direction.norm();

    if (!std::isfinite(norm) || norm < kEpsilon)
        return false;

    bearing = direction / norm;
    return bearing.allFinite();
}

// ------------------------------------------------------------
// Project Jacobian
//
// J = d(u, v) / d(X, Y, Z)
//       [ fx/Z     0     -fx*X/Z^2 ]
// J  =  [                          ]
//       [   0     fy/Z   -fy*Y/Z^2 ]
// ------------------------------------------------------------

bool Pinhole::projectJacobian(
    const Eigen::Vector3d &point,
    Eigen::Matrix<double, 2, 3> &J) const
{
    J.setZero();

    if (!point.allFinite())
        return false;

    const double X = point.x();
    const double Y = point.y();
    const double Z = point.z();

    if (Z <= kMinDepth)
        return false;

    const double invZ = 1.0 / Z;
    const double invZ2 = invZ * invZ;

    J(0, 0) = mFx * invZ;
    J(0, 1) = 0.0;
    J(0, 2) = -mFx * X * invZ2;

    J(1, 0) = 0.0;
    J(1, 1) = mFy * invZ;
    J(1, 2) = -mFy * Y * invZ2;

    return J.allFinite();
}

// ------------------------------------------------------------
// Camera type
// ------------------------------------------------------------

CameraType Pinhole::getType() const
{
    return CameraType::PINHOLE;
}

// ------------------------------------------------------------
// Camera parameters: [fx, fy, cx, cy]
// ------------------------------------------------------------

std::vector<double> Pinhole::getParameters() const
{
    return {
        mFx,
        mFy,
        mCx,
        mCy
    };
}

// ------------------------------------------------------------
// Intrinsic matrix K
// ------------------------------------------------------------

Eigen::Matrix3d Pinhole::toK() const
{
    Eigen::Matrix3d K;
    K << mFx, 0.0, mCx,
         0.0, mFy, mCy,
         0.0, 0.0, 1.0;
    return K;
}