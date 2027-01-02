#ifndef VIO_IMAGEVIEWER_H
#define VIO_IMAGEVIEWER_H

#include <QImage>
#include <QWidget>
#include <opencv2/core.hpp>

class QPaintEvent;

/**
 * @brief 相机跟踪帧二维图像显示控件。
 */
class ImageViewer : public QWidget
{
    Q_OBJECT

public:
    /**
     * @brief 构造图像显示控件并设置默认最小尺寸与缩放策略。
     * @param parent 父控件指针（可为空）。
     */
    explicit ImageViewer(QWidget* parent = nullptr);

    /**
     * @brief 默认析构函数。
     */
    ~ImageViewer() override = default;

    /**
     * @brief 更新当前显示的图像并触发重绘；输入为空或格式不支持时清空画面。
     * @param image 输入 OpenCV 图像（支持单通道灰度、3 通道或 4 通道图像）。
     * @param isRgb 为 true 时将 3/4 通道输入按 RGB/RGBA 解释；为 false 时按 OpenCV 默认 BGR/BGRA 解释（灰度图忽略此参数）。
     */
    void SetFrame(const cv::Mat& image, bool isRgb = false);

    /**
     * @brief 清空当前显示图像并恢复占位提示文本。
     */
    void Clear();

protected:
    /**
     * @brief Qt 绘制事件回调，按纵横比居中缩放渲染图像。
     * @param event Qt 绘制事件对象指针。
     */
    void paintEvent(QPaintEvent* event) override;

private:
    /**
     * @brief 将 OpenCV 图像深拷贝转换为独立持有内存的 QImage。
     * @param mat 输入图像矩阵。
     * @param isRgb 彩色通道顺序标志（true 为 RGB/RGBA，false 为 BGR/BGRA）。
     * @return 转换后的 QImage；空图或不支持的通道数/类型时返回空 QImage。
     */
    static QImage MatToQImage(const cv::Mat& mat, bool isRgb);

    QImage mImage;
};

#endif  // VIO_IMAGEVIEWER_H