#ifndef PINHOLE_H
#define PINHOLE_H

#include "CameraModels/GeometricCamera.h"

class Pinhole : public GeometricCamera
{
public:
    Pinhole(
        double fx,
        double fy,
        double cx,
        double cy,
        int width,
        int height);

    ~Pinhole() override = default;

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

private:
    double mFx;
    double mFy;
    double mCx;
    double mCy;
};

#endif // PINHOLE_H