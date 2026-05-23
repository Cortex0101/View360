#include "FisheyeUndistorter.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>

namespace view360::avm {
namespace {

constexpr float referenceWidth = 1280.0f;
constexpr float referenceHeight = 960.0f;
constexpr float focalLength = 910.0f;
constexpr float pixelPitchX = 3.0f;
constexpr float pixelPitchY = 3.0f;
constexpr float fishScale = 0.5f;
constexpr float undistortScale = 1.55f;
constexpr double calibratedUndistortBalance = 0.30;
const cv::Vec4f undistortToFishParams(0.18238692f, -0.08579553f, 0.03366532f, -0.00561911f);

cv::Vec2f mapUndistortedToFisheye(const cv::Size &inputSize, const cv::Size &outputSize, float x, float y)
{
    const float scaleX = inputSize.width / referenceWidth;
    const float scaleY = inputSize.height / referenceHeight;
    const float fishCenterX = inputSize.width * 0.5f;
    const float fishCenterY = inputSize.height * 0.5f;
    const float undistortedCenterX = outputSize.width * 0.5f;
    const float undistortedCenterY = outputSize.height * 0.5f;
    const float focalX = focalLength / pixelPitchX * fishScale * scaleX;
    const float focalY = focalLength / pixelPitchY * fishScale * scaleY;

    const float normalizedX = (x - undistortedCenterX) / focalX;
    const float normalizedY = (y - undistortedCenterY) / focalY;
    const float radius = std::sqrt(normalizedX * normalizedX + normalizedY * normalizedY);
    const float angle = std::atan(radius);
    const float angle2 = angle * angle;
    const float angle3 = angle2 * angle;
    const float angle5 = angle2 * angle3;
    const float angle7 = angle2 * angle5;
    const float angle9 = angle2 * angle7;
    const float distortedAngle = angle
        + undistortToFishParams[0] * angle3
        + undistortToFishParams[1] * angle5
        + undistortToFishParams[2] * angle7
        + undistortToFishParams[3] * angle9;
    const float scale = distortedAngle / (radius + 0.00001f);

    const float sourceX = (x - undistortedCenterX) / fishScale * scale + fishCenterX;
    const float sourceY = (y - undistortedCenterY) / fishScale * scale + fishCenterY;
    return cv::Vec2f(
        std::clamp(sourceX, 0.0f, static_cast<float>(inputSize.width - 1)),
        std::clamp(sourceY, 0.0f, static_cast<float>(inputSize.height - 1)));
}

} // namespace

bool FisheyeUndistorter::hasCalibration() const
{
    return m_hasCalibration;
}

QString FisheyeUndistorter::modelName() const
{
    return m_hasCalibration ? QStringLiteral("OpenCV fisheye calibration") : QStringLiteral("demo polynomial fallback");
}

void FisheyeUndistorter::setCalibration(const cv::Size &imageSize, const cv::Mat &cameraMatrix, const cv::Mat &distortionCoefficients)
{
    if (imageSize.empty() || cameraMatrix.empty() || distortionCoefficients.empty())
        return;

    m_calibrationImageSize = imageSize;
    cameraMatrix.convertTo(m_cameraMatrix, CV_64F);
    distortionCoefficients.reshape(1, 4).convertTo(m_distortionCoefficients, CV_64F);
    m_hasCalibration = true;
    m_inputSize = {};
    m_outputSize = {};
    m_mapX.release();
    m_mapY.release();
}

void FisheyeUndistorter::clearCalibration()
{
    m_hasCalibration = false;
    m_calibrationImageSize = {};
    m_cameraMatrix.release();
    m_distortionCoefficients.release();
    m_inputSize = {};
    m_outputSize = {};
    m_mapX.release();
    m_mapY.release();
}

void FisheyeUndistorter::prepareMap(const cv::Size &inputSize)
{
    ensureMap(inputSize);
}

cv::Size FisheyeUndistorter::outputSize() const
{
    return m_outputSize;
}

const cv::Mat &FisheyeUndistorter::mapX() const
{
    return m_mapX;
}

const cv::Mat &FisheyeUndistorter::mapY() const
{
    return m_mapY;
}

cv::Mat FisheyeUndistorter::undistort(const cv::Mat &image)
{
    if (image.empty())
        return {};

    ensureMap(image.size());

    cv::Mat undistorted;
    cv::remap(image, undistorted, m_mapX, m_mapY, cv::INTER_LINEAR);
    return undistorted;
}

void FisheyeUndistorter::ensureMap(const cv::Size &inputSize)
{
    if (inputSize == m_inputSize && !m_mapX.empty() && !m_mapY.empty())
        return;

    if (m_hasCalibration) {
        ensureCalibratedMap(inputSize);
        return;
    }

    ensureFallbackMap(inputSize);
}

void FisheyeUndistorter::ensureCalibratedMap(const cv::Size &inputSize)
{
    m_inputSize = inputSize;
    m_outputSize = inputSize;

    cv::Mat scaledCameraMatrix = m_cameraMatrix.clone();
    if (!m_calibrationImageSize.empty() && m_calibrationImageSize != inputSize) {
        const double scaleX = static_cast<double>(inputSize.width) / static_cast<double>(m_calibrationImageSize.width);
        const double scaleY = static_cast<double>(inputSize.height) / static_cast<double>(m_calibrationImageSize.height);
        scaledCameraMatrix.at<double>(0, 0) *= scaleX;
        scaledCameraMatrix.at<double>(0, 2) *= scaleX;
        scaledCameraMatrix.at<double>(1, 1) *= scaleY;
        scaledCameraMatrix.at<double>(1, 2) *= scaleY;
    }

    cv::Mat newCameraMatrix;
    cv::fisheye::estimateNewCameraMatrixForUndistortRectify(
        scaledCameraMatrix, m_distortionCoefficients, inputSize, cv::Matx33d::eye(), newCameraMatrix, calibratedUndistortBalance, inputSize);
    newCameraMatrix.at<double>(0, 2) = (static_cast<double>(inputSize.width) - 1.0) * 0.5;
    newCameraMatrix.at<double>(1, 2) = (static_cast<double>(inputSize.height) - 1.0) * 0.5;
    cv::fisheye::initUndistortRectifyMap(
        scaledCameraMatrix, m_distortionCoefficients, cv::Matx33d::eye(), newCameraMatrix, inputSize, CV_32FC1, m_mapX, m_mapY);
}

void FisheyeUndistorter::ensureFallbackMap(const cv::Size &inputSize)
{
    m_inputSize = inputSize;

    m_outputSize = cv::Size(
        static_cast<int>(inputSize.width * undistortScale),
        static_cast<int>(inputSize.height * undistortScale));
    m_mapX.create(m_outputSize, CV_32F);
    m_mapY.create(m_outputSize, CV_32F);

    for (int y = 0; y < m_outputSize.height; ++y) {
        float *rowX = m_mapX.ptr<float>(y);
        float *rowY = m_mapY.ptr<float>(y);
        for (int x = 0; x < m_outputSize.width; ++x) {
            const cv::Vec2f source = mapUndistortedToFisheye(inputSize, m_outputSize, static_cast<float>(x), static_cast<float>(y));
            rowX[x] = source[0];
            rowY[x] = source[1];
        }
    }
}

} // namespace view360::avm