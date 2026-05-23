#pragma once

#include <opencv2/core.hpp>

#include <QImage>

namespace view360::avm {

cv::Mat qImageToMat(const QImage &image);
QImage matToQImage(const cv::Mat &matrix);

} // namespace view360::avm