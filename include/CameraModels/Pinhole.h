#ifndef CAMERAMODELS_PINHOLE_H
#define CAMERAMODELS_PINHOLE_H

#include <assert.h>
#include "GeometricCamera.h"
#include "TwoViewReconstruction.h"

class Pinhole : public GeometricCamera
{

public:
    // 参数顺序：mvParameters = [fx, fy, cx, cy]
    Pinhole()
    {
        mvParameters.resize(4);
        mnId = nNextId++;
        mnType = CAM_PINHOLE;
        tvr = nullptr;
    }

    Pinhole(const std::vector<float> &_vParameters)
        : GeometricCamera(_vParameters), tvr(nullptr)
    {
        assert(mvParameters.size() == 4);
        mnId = nNextId++;
        mnType = CAM_PINHOLE;
    }

    Pinhole(Pinhole* pPinhole)
        : GeometricCamera(pPinhole->mvParameters), tvr(nullptr)
    {
        assert(mvParameters.size() == 4);
        mnId = nNextId++;
        mnType = CAM_PINHOLE;
    }

    ~Pinhole()
    {
        if (tvr) delete tvr;
    }

    cv::Point2f project(const cv::Point3f &p3D) override;
    Eigen::Vector2d project(const Eigen::Vector3d &v3D) override;
    Eigen::Vector2f project(const Eigen::Vector3f &v3D) override;
    cv::Point2f projectMat(const cv::Point3f &p3D) override;

    float uncertainty2(const Eigen::Matrix<double, 2, 1> &p2D) override;

    Eigen::Vector3f unprojectEig(const cv::Point2f &p2D) override;
    cv::Point3f unproject(const cv::Point2f &p2D) override;

    Eigen::Matrix<double, 2, 3> projectJac(const Eigen::Vector3d &v3D) override;
    cv::Mat projectJac(const cv::Point3f &p3D) override;

    bool ReconstructWithTwoViews(const std::vector<cv::KeyPoint> &vKeys1,
                                 const std::vector<cv::KeyPoint> &vKeys2,
                                 const std::vector<int> &vMatches12,
                                 Sophus::SE3f &T21,
                                 std::vector<cv::Point3f> &vP3D,
                                 std::vector<bool> &vbTriangulated) override;

    cv::Mat toK() override;
    Eigen::Matrix3f toK_() override;

    bool epipolarConstrain(GeometricCamera* pCamera2,
                           const cv::KeyPoint &kp1,
                           const cv::KeyPoint &kp2,
                           const Eigen::Matrix3f &R12,
                           const Eigen::Vector3f &t12,
                           const float sigmaLevel,
                           const float unc) override;

    bool matchAndtriangulate(const cv::KeyPoint &kp1,
                             const cv::KeyPoint &kp2,
                             GeometricCamera* pOther,
                             Sophus::SE3f &Tcw1,
                             Sophus::SE3f &Tcw2,
                             const float sigmaLevel1,
                             const float sigmaLevel2,
                             Eigen::Vector3f &x3Dtriangulated) override
    {
        return false; // 针孔模型通常直接走普通特征匹配+三角化路径
    }

    friend std::ostream& operator<<(std::ostream &os, const Pinhole &ph);
    friend std::istream& operator>>(std::istream &is, Pinhole &ph);

    bool IsEqual(GeometricCamera* pCam);

private:
    TwoViewReconstruction* tvr; // 单目两视图初始化器（延迟构造）
};

#endif // CAMERAMODELS_PINHOLE_H