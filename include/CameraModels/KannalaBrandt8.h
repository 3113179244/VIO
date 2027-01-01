#ifndef CAMERAMODELS_KANNALABRANDT8_H
#define CAMERAMODELS_KANNALABRANDT8_H

#include <assert.h>
#include "GeometricCamera.h"
#include "TwoViewReconstruction.h"

class KannalaBrandt8 : public GeometricCamera
{
    friend class boost::serialization::access;

    template<class Archive>
    void serialize(Archive& ar, const unsigned int version)
    {
        ar & boost::serialization::base_object<GeometricCamera>(*this);
    }

public:
    // 参数顺序：mvParameters = [fx, fy, cx, cy, k0, k1, k2, k3]
    KannalaBrandt8()
        : precision(1e-6f), tvr(nullptr)
    {
        mvParameters.resize(8);
        mnId = nNextId++;
        mnType = CAM_FISHEYE;
        mvLappingArea.resize(2);
    }

    KannalaBrandt8(const std::vector<float> &_vParameters)
        : GeometricCamera(_vParameters), precision(1e-6f), tvr(nullptr)
    {
        assert(mvParameters.size() == 8);
        mnId = nNextId++;
        mnType = CAM_FISHEYE;
        mvLappingArea.resize(2);
    }

    KannalaBrandt8(const std::vector<float> &_vParameters, const float _precision)
        : GeometricCamera(_vParameters), precision(_precision), tvr(nullptr)
    {
        assert(mvParameters.size() == 8);
        mnId = nNextId++;
        mnType = CAM_FISHEYE;
        mvLappingArea.resize(2);
    }

    KannalaBrandt8(KannalaBrandt8* pKannala)
        : GeometricCamera(pKannala->mvParameters), precision(pKannala->precision), tvr(nullptr)
    {
        assert(mvParameters.size() == 8);
        mnId = nNextId++;
        mnType = CAM_FISHEYE;
        mvLappingArea.resize(2);
    }

    ~KannalaBrandt8()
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

    // 鱼眼双目匹配与三角化（返回深度值）
    float TriangulateMatches(GeometricCamera* pCamera2,
                             const cv::KeyPoint &kp1,
                             const cv::KeyPoint &kp2,
                             const Eigen::Matrix3f &R12,
                             const Eigen::Vector3f &t12,
                             const float sigmaLevel,
                             const float unc,
                             Eigen::Vector3f &p3D);

    bool matchAndtriangulate(const cv::KeyPoint &kp1,
                             const cv::KeyPoint &kp2,
                             GeometricCamera* pOther,
                             Sophus::SE3f &Tcw1,
                             Sophus::SE3f &Tcw2,
                             const float sigmaLevel1,
                             const float sigmaLevel2,
                             Eigen::Vector3f &x3Dtriangulated) override;

    friend std::ostream& operator<<(std::ostream &os, const KannalaBrandt8 &kb);
    friend std::istream& operator>>(std::istream &is, KannalaBrandt8 &kb);

    bool IsEqual(GeometricCamera* pCam);

    // 鱼眼双目左右目重叠像素列区间 [leftLappingBegin, leftLappingEnd]
    std::vector<int> mvLappingArea;

private:
    const float precision; // 牛顿迭代反投影收敛阈值

    // 内部线性三角化辅助函数
    void Triangulate(const cv::Point2f &p1,
                     const cv::Point2f &p2,
                     const Eigen::Matrix<float, 3, 4> &Tcw1,
                     const Eigen::Matrix<float, 3, 4> &Tcw2,
                     Eigen::Vector3f &x3D);

    // 注意：成员声明顺序需与构造函数初始化列表一致，避免 -Wreorder 警告
    TwoViewReconstruction* tvr;
};

#endif // CAMERAMODELS_KANNALABRANDT8_H