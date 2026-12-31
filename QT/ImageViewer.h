#pragma once

#include <QImage>
#include <QWidget>
#include <opencv2/core.hpp>

class ImageViewWidget : public QWidget {
    Q_OBJECT
public:
    explicit ImageViewWidget(QWidget* parent = nullptr);

    void SetFrame(const cv::Mat& image);
    void Clear();

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    static QImage MatToQImage(const cv::Mat& mat);
    QImage m_image;
};
