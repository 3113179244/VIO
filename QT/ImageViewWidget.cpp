#include "ImageViewWidget.h"

#include <algorithm>

#include <QColor>
#include <QPainter>
#include <opencv2/imgproc.hpp>

namespace vio_ui {

ImageViewWidget::ImageViewWidget(QWidget* parent)
    : QWidget(parent) {
    setMinimumSize(280, 180);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
}

void ImageViewWidget::SetFrame(const cv::Mat& image) {
    if (image.empty()) {
        Clear();
        return;
    }
    m_image = MatToQImage(image);
    update();
}

void ImageViewWidget::Clear() {
    m_image = QImage();
    update();
}

QImage ImageViewWidget::MatToQImage(const cv::Mat& mat) {
    if (mat.type() == CV_8UC1) {
        return QImage(mat.data, mat.cols, mat.rows,
                      static_cast<int>(mat.step),
                      QImage::Format_Grayscale8).copy();
    }
    if (mat.type() == CV_8UC3) {
        cv::Mat rgb;
        cv::cvtColor(mat, rgb, cv::COLOR_BGR2RGB);
        return QImage(rgb.data, rgb.cols, rgb.rows,
                      static_cast<int>(rgb.step),
                      QImage::Format_RGB888).copy();
    }
    if (mat.type() == CV_8UC4) {
        cv::Mat rgba;
        cv::cvtColor(mat, rgba, cv::COLOR_BGRA2RGBA);
        return QImage(rgba.data, rgba.cols, rgba.rows,
                      static_cast<int>(rgba.step),
                      QImage::Format_RGBA8888).copy();
    }
    cv::Mat converted;
    mat.convertTo(converted, CV_8U);
    return MatToQImage(converted);
}

void ImageViewWidget::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.fillRect(rect(), QColor(255, 255, 255));
    painter.setPen(QColor(226, 232, 240));
    painter.drawRect(rect().adjusted(0, 0, -1, -1));

    if (m_image.isNull()) {
        painter.setPen(QColor(100, 116, 139));
        painter.drawText(rect(), Qt::AlignCenter, QStringLiteral("No Camera Frame"));
        return;
    }

    const QSize drawSize(std::max(1, width() - 2), std::max(1, height() - 2));
    const QImage scaled = m_image.scaled(drawSize,
                                         Qt::KeepAspectRatio,
                                         Qt::SmoothTransformation);
    const int x = (width() - scaled.width()) / 2;
    const int y = (height() - scaled.height()) / 2;
    painter.drawImage(x, y, scaled);
}

}  // namespace vio_ui