// include/CameraModels/GeometricCamera.h
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core/types.hpp>

enum class CameraType : uint8_t {
    Pinhole = 0,
    KannalaBrandt8 = 1
};

class GeometricCamera {
public:
    GeometricCamera(CameraType type, std::vector<double> params)
        : type_(type),
          id_(next_id_.fetch_add(1, std::memory_order_relaxed)),
          params_(std::move(params)) {}

    virtual ~GeometricCamera() = default;

    // 禁止基类值切片；模型本身无状态，通常通过 shared_ptr<const GeometricCamera> 共享
    GeometricCamera(const GeometricCamera&) = default;
    GeometricCamera& operator=(const GeometricCamera&) = default;
    GeometricCamera(GeometricCamera&&) noexcept = default;
    GeometricCamera& operator=(GeometricCamera&&) noexcept = default;

    // --- 核心虚接口（全部 const、double、返回是否成功） ---
    virtual bool Project(const Eigen::Vector3d& p3d, Eigen::Vector2d& uv) const = 0;

    // 返回单位方向射线 ||ray|| == 1（对 >180° 鱼眼同样成立）
    virtual bool Unproject(const Eigen::Vector2d& uv, Eigen::Vector3d& ray) const = 0;

    // d(uv) / d(p3d) ，用于 Ceres Analytic CostFunction 或快速前端雅可比
    virtual bool ProjectJacPoint(const Eigen::Vector3d& p3d,
                                 Eigen::Matrix<double, 2, 3>& J) const = 0;

    // 可选：在线内参标定时返回 d(uv) / d(params)
    virtual bool ProjectJacParams(const Eigen::Vector3d& p3d,
                                  Eigen::Matrix<double, 2, Eigen::Dynamic>& J) const = 0;

    virtual Eigen::Matrix3d ToK() const = 0;
    virtual bool IsEqual(const GeometricCamera& other) const = 0;
    virtual std::unique_ptr<GeometricCamera> Clone() const = 0;

    // --- 非虚便捷转发（避免虚函数表膨胀） ---
    bool Project(const Eigen::Vector3f& p3d, Eigen::Vector2f& uv) const {
        Eigen::Vector2d uv_d;
        if (!Project(p3d.cast<double>(), uv_d)) return false;
        uv = uv_d.cast<float>();
        return true;
    }

    bool Project(const cv::Point3f& p3d, cv::Point2f& uv) const {
        Eigen::Vector2d uv_d;
        if (!Project(Eigen::Vector3d(p3d.x, p3d.y, p3d.z), uv_d)) return false;
        uv = cv::Point2f(static_cast<float>(uv_d.x()), static_cast<float>(uv_d.y()));
        return true;
    }

    bool Unproject(const cv::Point2f& uv, Eigen::Vector3f& ray) const {
        Eigen::Vector3d ray_d;
        if (!Unproject(Eigen::Vector2d(uv.x, uv.y), ray_d)) return false;
        ray = ray_d.cast<float>();
        return true;
    }

    // 若需要更新内参（如离线/在线标定后），建议构造新实例替换指针以维持线程安全
    const std::vector<double>& Parameters() const noexcept { return params_; }
    double GetParameter(std::size_t i) const { return params_.at(i); }
    std::size_t ParamSize() const noexcept { return params_.size(); }

    uint32_t Id() const noexcept { return id_; }
    CameraType Type() const noexcept { return type_; }

    // 工厂函数：在 GeometricCamera.cc 中实现
    static std::shared_ptr<GeometricCamera> Create(
        const std::string& type_name,
        const std::vector<double>& params);

protected:
    CameraType type_;
    uint32_t id_;
    std::vector<double> params_;

    inline static std::atomic<uint32_t> next_id_{0}; // C++17 内联静态，线程安全
};