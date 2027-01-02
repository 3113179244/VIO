#include "ImageViewer.h"

#include <QColor>
#include <QPainter>
#include <QSizePolicy>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <iostream>

ImageViewer::ImageViewer(QWidget* parent)
    : QWidget(parent)
{
    setMinimumSize(280, 180);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
}

void ImageViewer::SetFrame(const cv::Mat& image, bool isRgb)
{
    if (image.empty())
    {
        Clear();
        return;
    }

    mImage = MatToQImage(image, isRgb);
    update();
}

void ImageViewer::Clear()
{
    mImage = QImage();
    update();
}

QImage ImageViewer::MatToQImage(const cv::Mat& mat, bool isRgb)
{
    if (mat.empty() || mat.rows <= 0 || mat.cols <= 0)
    {
        return QImage();
    }

    // 仅执行一次位深转换，避免非 1/3/4 通道输入引发无限递归
    cv::Mat src = mat;
    if (src.depth() != CV_8U)
    {
        mat.convertTo(src, CV_8U);
    }

    switch (src.type())
    {
        case CV_8UC1:
            return QImage(src.data,
                          src.cols,
                          src.rows,
                          static_cast<int>(src.step),
                          QImage::Format_Grayscale8).copy();

        case CV_8UC3:
        {
            if (isRgb)
            {
                return QImage(src.data,
                              src.cols,
                              src.rows,
                              static_cast<int>(src.step),
                              QImage::Format_RGB888).copy();
            }
            cv::Mat rgb;
            cv::cvtColor(src, rgb, cv::COLOR_BGR2RGB);
            return QImage(rgb.data,
                          rgb.cols,
                          rgb.rows,
                          static_cast<int>(rgb.step),
                          QImage::Format_RGB888).copy();
        }

        case CV_8UC4:
        {
            if (isRgb)
            {
                return QImage(src.data,
                              src.cols,
                              src.rows,
                              static_cast<int>(src.step),
                              QImage::Format_RGBA8888).copy();
            }
            cv::Mat rgba;
            cv::cvtColor(src, rgba, cv::COLOR_BGRA2RGBA);
            return QImage(rgba.data,
                          rgba.cols,
                          rgba.rows,
                          static_cast<int>(rgba.step),
                          QImage::Format_RGBA8888).copy();
        }

        default:
            std::cerr << "[WARN][ImageViewer] Unsupported image type: " << mat.type()
                      << " (channels=" << mat.channels()
                      << ", depth=" << mat.depth() << ")." << std::endl;
            return QImage();
    }
}

void ImageViewer::paintEvent(QPaintEvent* event)
{
    (void)event;

    QPainter painter(this);
    painter.fillRect(rect(), QColor(255, 255, 255));
    painter.setPen(QColor(226, 232, 240));
    painter.drawRect(rect().adjusted(0, 0, -1, -1));

    if (mImage.isNull())
    {
        painter.setPen(QColor(100, 116, 139));
        painter.drawText(rect(), Qt::AlignCenter, QStringLiteral("No Camera Frame"));
        return;
    }

    const QSize drawSize(std::max(1, width() - 2), std::max(1, height() - 2));
    const QImage scaled = mImage.scaled(drawSize,
                                        Qt::KeepAspectRatio,
                                        Qt::SmoothTransformation);
    const int x = (width() - scaled.width()) / 2;
    const int y = (height() - scaled.height()) / 2;
    painter.drawImage(x, y, scaled);
}