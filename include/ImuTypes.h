#ifndef IMUTYPES_H
#define IMUTYPES_H

#include <opencv2/core/core.hpp>

namespace IMU
{

class Point
{
public:
    Point(float acc_x, float acc_y, float acc_z,
          float ang_vel_x, float ang_vel_y, float ang_vel_z,
          double timestamp)
        : a(acc_x, acc_y, acc_z),
          w(ang_vel_x, ang_vel_y, ang_vel_z),
          t(timestamp) {}

    cv::Point3f a;  // 加速度 (m/s^2)
    cv::Point3f w;  // 角速度 (rad/s)
    double t;       // 时间戳 (s)
};

} // namespace IMU

#endif // IMUTYPES_H