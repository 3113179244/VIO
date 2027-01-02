#include "CameraModels/Pinhole.h"

#include <cmath>
#include <limits>
#include <stdexcept>

static constexpr double kEpsilon = 1e-12;
static constexpr double kMinDepth = 1e-9;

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
            "[ERROR][Pinhole] Non-finite camera parameters.");
    }

    if (fx <= 0.0 || fy <= 0.0)
    {
        throw std::invalid_argument(
            "[ERROR][Pinhole] Focal lengths must be positive.");
    }
}

Eigen::Vector2d Pinhole::Project(const Eigen::Vector3d& point) const
{
    const Eigen::Vector2d invalidPixel =
        Eigen::Vector2d::Constant(std::numeric_limits<double>::quiet_NaN());

    if (!point.allFinite() || point.z() <= kMinDepth)
        return invalidPixel;

    const Eigen::Vector2d pixel(
        mFx * point.x() / point.z() + mCx,
        mFy * point.y() / point.z() + mCy);
    return pixel.allFinite() ? pixel : invalidPixel;
}

Eigen::Vector3d Pinhole::Unproject(const Eigen::Vector2d& pixel) const
{
    const Eigen::Vector3d invalidBearing =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

    if (!pixel.allFinite())
        return invalidBearing;

    const double x = (pixel.x() - mCx) / mFx;
    const double y = (pixel.y() - mCy) / mFy;

    const Eigen::Vector3d direction(x, y, 1.0);
    const double norm = direction.norm();

    if (!std::isfinite(norm) || norm < kEpsilon)
        return invalidBearing;

    const Eigen::Vector3d bearing = direction / norm;
    return bearing.allFinite() ? bearing : invalidBearing;
}

Eigen::Matrix<double, 2, 3> Pinhole::ProjectJacobian(
    const Eigen::Vector3d& point) const
{
    const Eigen::Matrix<double, 2, 3> invalidJacobian =
        Eigen::Matrix<double, 2, 3>::Constant(std::numeric_limits<double>::quiet_NaN());

    if (!point.allFinite() || point.z() <= kMinDepth)
        return invalidJacobian;

    const double invZ = 1.0 / point.z();
    const double invZ2 = invZ * invZ;

    Eigen::Matrix<double, 2, 3> jacobian;
    jacobian << mFx * invZ, 0.0, -mFx * point.x() * invZ2,
                0.0, mFy * invZ, -mFy * point.y() * invZ2;

    return jacobian.allFinite() ? jacobian : invalidJacobian;
}

CameraType Pinhole::GetType() const
{
    return CameraType::Pinhole;
}

std::vector<double> Pinhole::GetParameters() const
{
    return {mFx, mFy, mCx, mCy};
}

Eigen::Matrix3d Pinhole::ToK() const
{
    Eigen::Matrix3d K;
    K << mFx, 0.0, mCx,
         0.0, mFy, mCy,
         0.0, 0.0, 1.0;
    return K;
}