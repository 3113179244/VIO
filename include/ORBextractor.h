#ifndef VIO_ORBEXTRACTOR_H
#define VIO_ORBEXTRACTOR_H

#include <opencv2/core.hpp>

#include <vector>

/**
 * @brief 多尺度 ORB 特征提取器（参考 ORB-SLAM3 实现，支持四叉树均匀分布与双目重叠区分区）。
 *
 * 线程安全说明：调用 operator() 会复用并覆写内部成员 mvImagePyramid，
 * 单个实例不支持多线程并发提取；双目模式下左右目应分别持有独立的 ORBextractor 实例。
 */
class ORBextractor
{
public:
    /**
     * @brief 构造 ORB 特征提取器，预计算金字塔尺度、各层特征预算、方向圆域边界与 BRIEF 采样模板。
     * @param nFeatures 每帧期望提取的特征点上限（个），要求 > 0。
     * @param scaleFactor 相邻金字塔层间的缩放因子（无量纲），要求有限且 > 1.0。
     * @param nLevels 图像金字塔层数（层），要求 >= 1。
     * @param iniThFast 初始 FAST 角点检测阈值（无量纲），要求位于 [0, 255]。
     * @param minThFast 网格无角点时的回退 FAST 阈值（无量纲），要求位于 [0, iniThFast]。
     * @throws std::invalid_argument 当任一参数越界或非有限时抛出。
     */
    ORBextractor(int nFeatures,
                 float scaleFactor,
                 int nLevels,
                 int iniThFast,
                 int minThFast);

    /**
     * @brief 默认析构函数。
     */
    ~ORBextractor() = default;

    /**
     * @brief 禁止拷贝构造，避免多个提取器意外共享 mvImagePyramid 的 cv::Mat 底层缓冲。
     */
    ORBextractor(const ORBextractor&) = delete;

    /**
     * @brief 禁止拷贝赋值。
     */
    ORBextractor& operator=(const ORBextractor&) = delete;

    /**
     * @brief 对单帧灰度图提取多尺度 ORB 特征点与 32 字节描述子。
     * @param image 输入单通道灰度图像，要求非空且类型为 CV_8UC1（原始分辨率，px）。
     * @param mask 可选特征掩膜（为空表示不掩膜；非空时要求尺寸与 image 一致且类型为 CV_8UC1，
     *             仅保留像素值非 0 区域内的特征点）。
     * @param keypoints 输出特征点列表（坐标已还原至第 0 层像素坐标系，unit: pixel；
     *                  遵循 OpenCV 约定，kp.angle 单位为度 [0, 360)，kp.octave 为所在金字塔层）。
     *                  若传入非空 lappingArea，则按区间分区排列：
     *                  [0, monoIndex) 位于重叠区外，[monoIndex, N) 位于重叠区内。
     * @param descriptors 输出描述子矩阵（CV_8U，尺寸 N x 32，行序与 keypoints 严格一一对应）。
     * @param lappingArea 可选水平重叠区闭区间 [begin, end]（unit: pixel，对应原图宽度 [0, cols - 1]）；
     *                    为空时不做双目重叠区分区。
     * @return 成功时返回非负分区索引 monoIndex（无 lappingArea 时等于 keypoints.size()）；
     *         输入图像、掩膜或 overlapping 区间非法时输出错误日志并返回 -1。
     *         图像合法但未检出任何角点属正常分支，会清空输出并返回 0。
     */
    int operator()(const cv::Mat& image,
                   const cv::Mat& mask,
                   std::vector<cv::KeyPoint>& keypoints,
                   cv::Mat& descriptors,
                   const std::vector<int>& lappingArea = {});

    /**
     * @brief 获取每帧目标特征点上限（个）。
     * @return 目标特征点数。
     */
    int GetMaxFeatures() const noexcept { return mnFeatures; }

    /**
     * @brief 获取图像金字塔层数（层）。
     * @return 金字塔层数。
     */
    int GetLevels() const noexcept { return mnLevels; }

    /**
     * @brief 获取相邻金字塔层间的缩放因子（无量纲）。
     * @return 缩放因子（> 1.0）。
     */
    float GetScaleFactor() const noexcept { return mfScaleFactor; }

    /**
     * @brief 获取初始 FAST 角点阈值。
     * @return 初始阈值 [0, 255]。
     */
    int GetIniThFast() const noexcept { return mnIniThFast; }

    /**
     * @brief 获取回退最小 FAST 角点阈值。
     * @return 最小阈值 [0, 255]。
     */
    int GetMinThFast() const noexcept { return mnMinThFast; }

    /**
     * @brief 获取各金字塔层相对于第 0 层的尺度因子（第 0 层为 1.0）。
     * @return 长度为 mnLevels 的只读引用。
     */
    const std::vector<float>& GetScaleFactors() const noexcept { return mvScaleFactor; }

    /**
     * @brief 获取各金字塔层尺度因子的倒数（第 0 层为 1.0）。
     * @return 长度为 mnLevels 的只读引用。
     */
    const std::vector<float>& GetInverseScaleFactors() const noexcept { return mvInvScaleFactor; }

    /**
     * @brief 获取各金字塔层的尺度方差 sigma^2（scaleFactor^2）。
     * @return 长度为 mnLevels 的只读引用。
     */
    const std::vector<float>& GetScaleSigmaSquares() const noexcept { return mvLevelSigma2; }

    /**
     * @brief 获取各金字塔层尺度方差的倒数 1 / sigma^2。
     * @return 长度为 mnLevels 的只读引用。
     */
    const std::vector<float>& GetInverseScaleSigmaSquares() const noexcept { return mvInvLevelSigma2; }

    /**
     * @brief 获取最近一次提取所构建的图像金字塔只读视图。
     * @note 返回的引用及内部 cv::Mat 视图仅在下一次调用 operator() 或对象析构前有效；
     *       每层逻辑尺寸为该层缩放后的实际图像尺寸（不含边界填充）。
     * @return 长度为 mnLevels 的灰度金字塔向量只读引用。
     */
    const std::vector<cv::Mat>& GetImagePyramid() const noexcept { return mvImagePyramid; }

private:
    /**
     * @brief 按预先分配的尺寸构建带镜像边界缓冲的图像金字塔，结果存入 mvImagePyramid。
     * @param image 输入第 0 层单通道灰度图（CV_8UC1，已由调用方完成有效性检查）。
     */
    void ComputePyramid(const cv::Mat& image);

    /**
     * @brief 在各金字塔层上执行网格化双阈值 FAST 检测、四叉树筛选与灰度质心方向计算。
     * @param mask 可选第 0 层掩膜（空矩阵或已校验为同尺寸 CV_8UC1）。
     * @param allKeypoints 输出长度为 mnLevels 的各层关键点容器（坐标位于对应金字塔层像素系）。
     */
    void ComputeKeyPointsOctTree(
        const cv::Mat& mask,
        std::vector<std::vector<cv::KeyPoint>>& allKeypoints) const;

    /**
     * @brief 使用四叉树分裂策略在指定区域内均匀保留目标数量的高响应特征点。
     * @param toDistributeKeys 当前层待筛选的候选角点集合（坐标位于当前层像素系）。
     * @param minX 有效检测区域左边界（pixel，含）。
     * @param maxX 有效检测区域右边界（pixel，不含）。
     * @param minY 有效检测区域上边界（pixel，含）。
     * @param maxY 有效检测区域下边界（pixel，不含）。
     * @param targetFeatures 当前层目标保留的特征点上限（个）。
     * @return 经四叉树筛选后的特征点列表。
     */
    std::vector<cv::KeyPoint> DistributeOctTree(
        const std::vector<cv::KeyPoint>& toDistributeKeys,
        int minX,
        int maxX,
        int minY,
        int maxY,
        int targetFeatures) const;

    int mnFeatures = 0;
    float mfScaleFactor = 1.2f;
    int mnLevels = 0;
    int mnIniThFast = 20;
    int mnMinThFast = 7;

    std::vector<cv::Point> mvPattern;          // 512 个采样点（256 对），用于计算 32 字节 BRIEF 描述子
    std::vector<int> mvFeaturesPerLevel;       // 各金字塔层目标特征点数分配
    std::vector<int> mvUmax;                   // 灰度质心圆域（半径 kHalfPatchSize）各行水平半宽

    std::vector<float> mvScaleFactor;          // scale^level
    std::vector<float> mvInvScaleFactor;       // 1 / scale^level
    std::vector<float> mvLevelSigma2;          // (scale^level)^2
    std::vector<float> mvInvLevelSigma2;       // 1 / (scale^level)^2

    std::vector<cv::Mat> mvImagePyramid;       // 最近一次提取的图像金字塔 ROI 视图
};

#endif  // VIO_ORBEXTRACTOR_H