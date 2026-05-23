#include "AvmStitcher.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace view360::avm {
namespace {

constexpr int outputWidth = 900;
constexpr int outputHeight = 1200;
const cv::Size outputSize(outputWidth, outputHeight);

constexpr float markerCellSize = 90.0f;
constexpr float frontBackCells = 6.0f;
constexpr float sideCells = 9.0f;
constexpr float frontBackGap = markerCellSize * (frontBackCells - 2.0f);
constexpr float sideGap = markerCellSize * (sideCells - 2.0f);
constexpr float frontBackSpan = markerCellSize * frontBackCells;
constexpr float sideSpan = markerCellSize * sideCells;
constexpr float canvasCenterX = outputWidth * 0.5f;
constexpr float canvasCenterY = outputHeight * 0.5f;
constexpr float leftX0 = canvasCenterX - frontBackSpan * 0.5f;
constexpr float leftX1 = leftX0 + markerCellSize;
constexpr float rightX0 = leftX1 + frontBackGap;
constexpr float rightX1 = rightX0 + markerCellSize;
constexpr float frontY0 = canvasCenterY - sideSpan * 0.5f;
constexpr float frontY1 = frontY0 + markerCellSize;
constexpr float backY0 = frontY1 + sideGap;
constexpr float backY1 = backY0 + markerCellSize;

std::vector<cv::Point2f> frontBackTargetPoints()
{
    return {{leftX0, frontY1}, {leftX0, frontY0}, {leftX1, frontY1}, {leftX1, frontY0},
        {rightX0, frontY1}, {rightX0, frontY0}, {rightX1, frontY1}, {rightX1, frontY0}};
}

std::vector<cv::Point2f> backTargetPoints()
{
    return {{rightX1, backY0}, {rightX1, backY1}, {rightX0, backY0}, {rightX0, backY1},
        {leftX1, backY0}, {leftX1, backY1}, {leftX0, backY0}, {leftX0, backY1}};
}

std::vector<cv::Point2f> leftTargetPoints()
{
    return {{leftX1, backY1}, {leftX0, backY1}, {leftX1, backY0}, {leftX0, backY0},
        {leftX1, frontY1}, {leftX0, frontY1}, {leftX1, frontY0}, {leftX0, frontY0}};
}

std::vector<cv::Point2f> rightTargetPoints()
{
    return {{rightX0, frontY0}, {rightX1, frontY0}, {rightX0, frontY1}, {rightX1, frontY1},
        {rightX0, backY0}, {rightX1, backY0}, {rightX0, backY1}, {rightX1, backY1}};
}

cv::Mat targetMask(CameraRole role)
{
    std::vector<cv::Point2f> points = AvmStitcher::targetPoints(role);
    std::vector<cv::Point2f> hull;
    cv::convexHull(points, hull);

    std::vector<cv::Point> polygon;
    polygon.reserve(hull.size());
    for (const cv::Point2f &point : hull)
        polygon.emplace_back(cvRound(point.x), cvRound(point.y));

    cv::Mat mask = cv::Mat::zeros(outputSize, CV_8UC1);
    cv::fillConvexPoly(mask, polygon, cv::Scalar(255), cv::LINE_AA);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 4);
    cv::GaussianBlur(mask, mask, cv::Size(45, 45), 0);
    return mask;
}

cv::Mat imageContentMask(const cv::Mat &image)
{
    cv::Mat blackMask;
    cv::inRange(image, cv::Scalar(0, 0, 0), cv::Scalar(2, 2, 2), blackMask);

    cv::Mat contentMask;
    cv::bitwise_not(blackMask, contentMask);
    cv::erode(contentMask, contentMask, cv::Mat(), cv::Point(-1, -1), 1);
    cv::GaussianBlur(contentMask, contentMask, cv::Size(15, 15), 0);
    return contentMask;
}

} // namespace

std::vector<cv::Point2f> AvmStitcher::targetPoints(CameraRole role)
{
    switch (role) {
    case CameraRole::Back:
        return backTargetPoints();
    case CameraRole::Left:
        return leftTargetPoints();
    case CameraRole::Right:
        return rightTargetPoints();
    default:
        return frontBackTargetPoints();
    }
}

cv::Size AvmStitcher::birdViewSize(CameraRole)
{
    return outputSize;
}

cv::Mat AvmStitcher::computeHomography(CameraRole role, const CameraCalibration &calibration)
{
    if (!calibration.isComplete() || calibration.imageSize.empty())
        return {};

    std::vector<cv::Point2f> sourcePoints;
    sourcePoints.reserve(calibration.normalizedPoints.size());
    for (const cv::Point2f &point : calibration.normalizedPoints) {
        sourcePoints.emplace_back(
            point.x * static_cast<float>(calibration.imageSize.width),
            point.y * static_cast<float>(calibration.imageSize.height));
    }

    return cv::findHomography(sourcePoints, targetPoints(role), 0);
}

cv::Mat AvmStitcher::warpCamera(CameraRole role, const cv::Mat &sourceImage, const cv::Mat &homography)
{
    if (sourceImage.empty() || homography.empty())
        return {};

    cv::Mat warped;
    cv::warpPerspective(sourceImage, warped, homography, birdViewSize(role), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
    return warped;
}

cv::Mat AvmStitcher::stitch(const std::array<cv::Mat, cameraRoleCount()> &birdViews)
{
    cv::Mat accumulated = cv::Mat::zeros(outputSize, CV_32FC3);
    cv::Mat weights = cv::Mat::zeros(outputSize, CV_32FC1);

    for (int roleIndex = 0; roleIndex < cameraRoleCount(); ++roleIndex) {
        const cv::Mat &birdView = birdViews[roleIndex];
        if (birdView.empty())
            continue;

        cv::Mat resized;
        if (birdView.size() != outputSize)
            cv::resize(birdView, resized, outputSize);
        else
            resized = birdView;

        cv::Mat mask;
        cv::min(targetMask(static_cast<CameraRole>(roleIndex)), imageContentMask(resized), mask);

        cv::Mat maskFloat;
        mask.convertTo(maskFloat, CV_32FC1, 1.0 / 255.0);

        cv::Mat imageFloat;
        resized.convertTo(imageFloat, CV_32FC3);
        std::vector<cv::Mat> maskChannels(3, maskFloat);
        cv::Mat mask3;
        cv::merge(maskChannels, mask3);

        accumulated += imageFloat.mul(mask3);
        weights += maskFloat;
    }

    cv::Mat result = cv::Mat::zeros(outputSize, CV_8UC3);
    for (int y = 0; y < accumulated.rows; ++y) {
        const cv::Vec3f *accumulatedRow = accumulated.ptr<cv::Vec3f>(y);
        const float *weightRow = weights.ptr<float>(y);
        cv::Vec3b *resultRow = result.ptr<cv::Vec3b>(y);
        for (int x = 0; x < accumulated.cols; ++x) {
            const float weight = weightRow[x];
            if (weight > 0.001f) {
                const cv::Vec3f color = accumulatedRow[x] / weight;
                resultRow[x] = cv::Vec3b(
                    cv::saturate_cast<uchar>(color[0]),
                    cv::saturate_cast<uchar>(color[1]),
                    cv::saturate_cast<uchar>(color[2]));
            }
        }
    }

    cv::rectangle(result, cv::Rect(350, 450, 200, 300), cv::Scalar(20, 24, 32), cv::FILLED);
    return result;
}

} // namespace view360::avm