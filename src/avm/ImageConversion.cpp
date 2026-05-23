#include "ImageConversion.h"

#include <opencv2/imgproc.hpp>

namespace view360::avm {

cv::Mat qImageToMat(const QImage &image)
{
    if (image.isNull())
        return {};

    const QImage rgbaImage = image.convertToFormat(QImage::Format_RGBA8888);
    cv::Mat rgba(rgbaImage.height(), rgbaImage.width(), CV_8UC4,
        const_cast<uchar *>(rgbaImage.constBits()), rgbaImage.bytesPerLine());

    cv::Mat bgr;
    cv::cvtColor(rgba, bgr, cv::COLOR_RGBA2BGR);
    return bgr.clone();
}

QImage matToQImage(const cv::Mat &matrix)
{
    if (matrix.empty())
        return {};

    cv::Mat rgba;
    if (matrix.channels() == 1)
        cv::cvtColor(matrix, rgba, cv::COLOR_GRAY2RGBA);
    else if (matrix.channels() == 3)
        cv::cvtColor(matrix, rgba, cv::COLOR_BGR2RGBA);
    else if (matrix.channels() == 4)
        cv::cvtColor(matrix, rgba, cv::COLOR_BGRA2RGBA);
    else
        return {};

    return QImage(rgba.data, rgba.cols, rgba.rows, static_cast<int>(rgba.step), QImage::Format_RGBA8888).copy();
}

} // namespace view360::avm