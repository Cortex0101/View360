#pragma once

#include <opencv2/core.hpp>

#include <QString>

namespace view360::avm {

class FisheyeUndistorter
{
public:
    bool hasCalibration() const;
    QString modelName() const;
    void setCalibration(const cv::Size &imageSize, const cv::Mat &cameraMatrix, const cv::Mat &distortionCoefficients);
    void clearCalibration();
    void prepareMap(const cv::Size &inputSize);
    cv::Size outputSize() const;
    const cv::Mat &mapX() const;
    const cv::Mat &mapY() const;
    cv::Mat undistort(const cv::Mat &image);

private:
    void ensureMap(const cv::Size &inputSize);
    void ensureCalibratedMap(const cv::Size &inputSize);
    void ensureFallbackMap(const cv::Size &inputSize);

    cv::Size m_inputSize;
    cv::Size m_outputSize;
    cv::Size m_calibrationImageSize;
    cv::Mat m_cameraMatrix;
    cv::Mat m_distortionCoefficients;
    cv::Mat m_mapX;
    cv::Mat m_mapY;
    bool m_hasCalibration = false;
};

} // namespace view360::avm