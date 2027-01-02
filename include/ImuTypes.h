#ifndef VIO_IMUTYPES_H
#define VIO_IMUTYPES_H

#include <opencv2/core.hpp>

/**
 * @brief 单帧 IMU 原始测量数据（定义在机体/IMU 坐标系 B 下）。
 */
class ImuType
{
public:
    /**
     * @brief 构造单帧 IMU 测量数据。
     * @param accX 线加速度 x 分量（m/s^2）。
     * @param accY 线加速度 y 分量（m/s^2）。
     * @param accZ 线加速度 z 分量（m/s^2）。
     * @param angVelX 角速度 x 分量（rad/s）。
     * @param angVelY 角速度 y 分量（rad/s）。
     * @param angVelZ 角速度 z 分量（rad/s）。
     * @param timestamp 测量时间戳（s）。
     */
    ImuType(float accX,
            float accY,
            float accZ,
            float angVelX,
            float angVelY,
            float angVelZ,
            double timestamp)
        : mAcc(accX, accY, accZ),
          mGyro(angVelX, angVelY, angVelZ),
          mTimestamp(timestamp)
    {
    }

    /**
     * @brief 获取线加速度测量值（B 系，单位：m/s^2）。
     * @return 加速度三维向量的只读引用。
     */
    const cv::Point3f& GetAcc() const { return mAcc; }

    /**
     * @brief 获取角速度测量值（B 系，单位：rad/s）。
     * @return 角速度三维向量的只读引用。
     */
    const cv::Point3f& GetGyro() const { return mGyro; }

    /**
     * @brief 获取 IMU 测量时间戳（单位：s）。
     * @return 秒级时间戳。
     */
    double GetTimestamp() const { return mTimestamp; }

private:
    cv::Point3f mAcc{0.0f, 0.0f, 0.0f};
    cv::Point3f mGyro{0.0f, 0.0f, 0.0f};
    double mTimestamp = 0.0;
};

#endif  // VIO_IMUTYPES_H