#include "AvmStitcher.h"

#include "ImageConversion.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <QImage>

#include <array>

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

constexpr int centerVehiclePaddingX = 18;
constexpr int centerVehiclePaddingY = 22;

const cv::Rect centerVehicleRect(
    cvRound(leftX1) + centerVehiclePaddingX,
    cvRound(frontY1) + centerVehiclePaddingY,
    cvRound(rightX0 - leftX1) - centerVehiclePaddingX * 2,
    cvRound(backY0 - frontY1) - centerVehiclePaddingY * 2);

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

const cv::Mat &cachedTargetMask(CameraRole role)
{
    static const std::array<cv::Mat, cameraRoleCount()> masks = {
        targetMask(CameraRole::Front),
        targetMask(CameraRole::Right),
        targetMask(CameraRole::Back),
        targetMask(CameraRole::Left),
    };
    return masks[static_cast<int>(role)];
}

const cv::Rect &cachedTargetBounds(CameraRole role)
{
    static const std::array<cv::Rect, cameraRoleCount()> bounds = {
        cv::boundingRect(cachedTargetMask(CameraRole::Front)),
        cv::boundingRect(cachedTargetMask(CameraRole::Right)),
        cv::boundingRect(cachedTargetMask(CameraRole::Back)),
        cv::boundingRect(cachedTargetMask(CameraRole::Left)),
    };
    return bounds[static_cast<int>(role)];
}

const cv::Rect &cachedTargetUnionBounds()
{
    static const cv::Rect bounds = cachedTargetBounds(CameraRole::Front)
        | cachedTargetBounds(CameraRole::Right)
        | cachedTargetBounds(CameraRole::Back)
        | cachedTargetBounds(CameraRole::Left);
    return bounds;
}

const std::array<cv::Mat, cameraRoleCount()> &cachedNormalizedRoiMasks3()
{
    static const std::array<cv::Mat, cameraRoleCount()> masks = [] {
        const cv::Rect unionBounds = cachedTargetUnionBounds() & cv::Rect(0, 0, outputWidth, outputHeight);
        cv::Mat weightSum = cv::Mat::zeros(unionBounds.size(), CV_32FC1);
        std::array<cv::Mat, cameraRoleCount()> roleMasks;

        for (int roleIndex = 0; roleIndex < cameraRoleCount(); ++roleIndex) {
            const CameraRole role = static_cast<CameraRole>(roleIndex);
            const cv::Rect bounds = cachedTargetBounds(role) & cv::Rect(0, 0, outputWidth, outputHeight);
            const cv::Rect localBounds(bounds.x - unionBounds.x, bounds.y - unionBounds.y, bounds.width, bounds.height);

            cachedTargetMask(role)(bounds).convertTo(roleMasks[roleIndex], CV_32FC1, 1.0 / 255.0);
            weightSum(localBounds) += roleMasks[roleIndex];
        }

        weightSum.setTo(1.0f, weightSum <= 0.001f);

        std::array<cv::Mat, cameraRoleCount()> normalizedMasks;
        for (int roleIndex = 0; roleIndex < cameraRoleCount(); ++roleIndex) {
            const CameraRole role = static_cast<CameraRole>(roleIndex);
            const cv::Rect bounds = cachedTargetBounds(role) & cv::Rect(0, 0, outputWidth, outputHeight);
            const cv::Rect localBounds(bounds.x - unionBounds.x, bounds.y - unionBounds.y, bounds.width, bounds.height);

            cv::Mat normalizedMask;
            cv::divide(roleMasks[roleIndex], weightSum(localBounds), normalizedMask);
            cv::merge(std::vector<cv::Mat>(3, normalizedMask), normalizedMasks[roleIndex]);
        }

        return normalizedMasks;
    }();
    return masks;
}

cv::Mat imageContentMask(const cv::Mat &image)
{
    cv::Mat blackMask;
    cv::inRange(image, cv::Scalar(0, 0, 0), cv::Scalar(2, 2, 2), blackMask);

    cv::Mat contentMask;
    cv::bitwise_not(blackMask, contentMask);
    return contentMask;
}

const cv::Mat &cachedCenterVehicle()
{
    static const cv::Mat vehicle = [] {
        QImage source(QStringLiteral(":/art/su7.png"));
        if (source.isNull())
            return cv::Mat();

        QImage image = source.convertToFormat(QImage::Format_RGBA8888);
        cv::Mat rgba(image.height(), image.width(), CV_8UC4,
            const_cast<uchar *>(image.constBits()), image.bytesPerLine());

        cv::Mat bgr;
        cv::cvtColor(rgba, bgr, cv::COLOR_RGBA2BGR);

        cv::Mat nonBlackMask;
        cv::inRange(bgr, cv::Scalar(8, 8, 8), cv::Scalar(255, 255, 255), nonBlackMask);
        std::vector<cv::Point> nonBlackPoints;
        cv::findNonZero(nonBlackMask, nonBlackPoints);
        if (nonBlackPoints.empty())
            return cv::Mat();

        const cv::Rect cropBounds = cv::boundingRect(nonBlackPoints);
        cv::Mat croppedRgba = rgba(cropBounds).clone();
        cv::rotate(croppedRgba, croppedRgba, cv::ROTATE_90_COUNTERCLOCKWISE);

        QImage croppedImage(croppedRgba.data,
            croppedRgba.cols,
            croppedRgba.rows,
            static_cast<int>(croppedRgba.step),
            QImage::Format_RGBA8888);

        const QImage scaled = croppedImage.scaled(
            centerVehicleRect.width,
            centerVehicleRect.height,
            Qt::KeepAspectRatio,
            Qt::SmoothTransformation);

        QImage finalImage(centerVehicleRect.width, centerVehicleRect.height, QImage::Format_RGBA8888);
        finalImage.fill(Qt::transparent);

        const int offsetX = std::max(0, (centerVehicleRect.width - scaled.width()) / 2);
        const int offsetY = std::max(0, (centerVehicleRect.height - scaled.height()) / 2);
        for (int y = 0; y < scaled.height(); ++y) {
            memcpy(finalImage.scanLine(offsetY + y) + offsetX * 4, scaled.constScanLine(y), static_cast<size_t>(scaled.width()) * 4);
        }

        cv::Mat finalRgba(finalImage.height(), finalImage.width(), CV_8UC4,
            const_cast<uchar *>(finalImage.constBits()), finalImage.bytesPerLine());
        cv::Mat finalBgr;
        cv::cvtColor(finalRgba, finalBgr, cv::COLOR_RGBA2BGR);

        cv::Mat alphaMask;
        cv::inRange(finalBgr, cv::Scalar(10, 10, 10), cv::Scalar(255, 255, 255), alphaMask);
        cv::GaussianBlur(alphaMask, alphaMask, cv::Size(9, 9), 0);

        std::vector<cv::Mat> channels;
        cv::split(finalRgba, channels);
        channels[3] = alphaMask;

        cv::Mat maskedRgba;
        cv::merge(channels, maskedRgba);
        return maskedRgba;
    }();
    return vehicle;
}

void overlayCenterVehicle(cv::Mat &result)
{
    const cv::Mat &vehicle = cachedCenterVehicle();
    if (vehicle.empty() || result.empty()) {
        cv::rectangle(result, centerVehicleRect, cv::Scalar(20, 24, 32), cv::FILLED);
        return;
    }

    cv::Mat destinationRoi = result(centerVehicleRect);
    std::vector<cv::Mat> vehicleChannels;
    cv::split(vehicle, vehicleChannels);

    cv::Mat alphaFloat;
    vehicleChannels[3].convertTo(alphaFloat, CV_32FC1, 1.0 / 255.0);
    cv::Mat inverseAlphaFloat = 1.0f - alphaFloat;

    cv::Mat alpha3;
    cv::merge(std::vector<cv::Mat>(3, alphaFloat), alpha3);
    cv::Mat inverseAlpha3;
    cv::merge(std::vector<cv::Mat>(3, inverseAlphaFloat), inverseAlpha3);

    cv::Mat vehicleBgr;
    cv::cvtColor(vehicle, vehicleBgr, cv::COLOR_RGBA2BGR);
    cv::Mat vehicleFloat;
    vehicleBgr.convertTo(vehicleFloat, CV_32FC3);

    cv::Mat destinationFloat;
    destinationRoi.convertTo(destinationFloat, CV_32FC3);

    cv::Mat blended = vehicleFloat.mul(alpha3) + destinationFloat.mul(inverseAlpha3);
    blended.convertTo(destinationRoi, CV_8UC3);
}

void fillCenterGap(cv::Mat &result)
{
    if (result.empty())
        return;

    const int leftSampleX = std::max(0, centerVehicleRect.x - 1);
    const int rightSampleX = std::min(result.cols - 1, centerVehicleRect.x + centerVehicleRect.width);
    const int topSampleY = std::max(0, centerVehicleRect.y - 1);
    const int bottomSampleY = std::min(result.rows - 1, centerVehicleRect.y + centerVehicleRect.height);

    cv::Mat leftStrip = result(cv::Rect(leftSampleX, centerVehicleRect.y, 1, centerVehicleRect.height)).clone();
    cv::Mat rightStrip = result(cv::Rect(rightSampleX, centerVehicleRect.y, 1, centerVehicleRect.height)).clone();
    cv::Mat horizontalSeeds;
    cv::hconcat(leftStrip, rightStrip, horizontalSeeds);
    cv::Mat horizontalFill;
    cv::resize(horizontalSeeds, horizontalFill, centerVehicleRect.size(), 0.0, 0.0, cv::INTER_LINEAR);

    cv::Mat topStrip = result(cv::Rect(centerVehicleRect.x, topSampleY, centerVehicleRect.width, 1)).clone();
    cv::Mat bottomStrip = result(cv::Rect(centerVehicleRect.x, bottomSampleY, centerVehicleRect.width, 1)).clone();
    cv::Mat verticalSeeds;
    cv::vconcat(topStrip, bottomStrip, verticalSeeds);
    cv::Mat verticalFill;
    cv::resize(verticalSeeds, verticalFill, centerVehicleRect.size(), 0.0, 0.0, cv::INTER_LINEAR);

    cv::Mat horizontalFloat;
    horizontalFill.convertTo(horizontalFloat, CV_32FC3);
    cv::Mat verticalFloat;
    verticalFill.convertTo(verticalFloat, CV_32FC3);

    cv::Mat blended = horizontalFloat * 0.6f + verticalFloat * 0.4f;
    cv::GaussianBlur(blended, blended, cv::Size(0, 0), 5.0);
    blended.convertTo(result(centerVehicleRect), CV_8UC3);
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

cv::Rect AvmStitcher::targetBounds(CameraRole role)
{
    return cachedTargetBounds(role);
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

    cv::Mat warped = cv::Mat::zeros(birdViewSize(role), sourceImage.type());
    const cv::Rect bounds = cachedTargetBounds(role) & cv::Rect(0, 0, warped.cols, warped.rows);
    if (bounds.empty())
        return warped;

    cv::Mat translate = cv::Mat::eye(3, 3, homography.type());
    translate.at<double>(0, 2) = -static_cast<double>(bounds.x);
    translate.at<double>(1, 2) = -static_cast<double>(bounds.y);
    cv::Mat localHomography = translate * homography;

    cv::Mat warpedRoi;
    cv::warpPerspective(sourceImage, warpedRoi, localHomography, bounds.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
    warpedRoi.copyTo(warped(bounds));
    return warped;
}

cv::Mat AvmStitcher::stitch(const std::array<cv::Mat, cameraRoleCount()> &birdViews)
{
    cv::Mat result = cv::Mat::zeros(outputSize, CV_8UC3);
    const cv::Rect normalizeBounds = cachedTargetUnionBounds() & cv::Rect(0, 0, outputWidth, outputHeight);
    if (normalizeBounds.empty()) {
        cv::rectangle(result, cv::Rect(350, 450, 200, 300), cv::Scalar(20, 24, 32), cv::FILLED);
        return result;
    }

    cv::Mat accumulated = cv::Mat::zeros(normalizeBounds.size(), CV_32FC3);
    cv::Mat weights = cv::Mat::zeros(normalizeBounds.size(), CV_32FC1);

    for (int roleIndex = 0; roleIndex < cameraRoleCount(); ++roleIndex) {
        const CameraRole role = static_cast<CameraRole>(roleIndex);
        const cv::Mat &birdView = birdViews[roleIndex];
        if (birdView.empty())
            continue;

        cv::Mat resized;
        if (birdView.size() != outputSize)
            cv::resize(birdView, resized, outputSize);
        else
            resized = birdView;

        const cv::Rect bounds = cachedTargetBounds(role) & cv::Rect(0, 0, resized.cols, resized.rows);
        if (bounds.empty())
            continue;
        const cv::Rect localBounds(bounds.x - normalizeBounds.x, bounds.y - normalizeBounds.y, bounds.width, bounds.height);

        const cv::Mat resizedRoi = resized(bounds);
        const cv::Mat targetMaskRoi = cachedTargetMask(role)(bounds);

        cv::Mat mask;
        cv::min(targetMaskRoi, imageContentMask(resizedRoi), mask);

        cv::Mat maskFloat;
        mask.convertTo(maskFloat, CV_32FC1, 1.0 / 255.0);

        cv::Mat imageFloat;
        resizedRoi.convertTo(imageFloat, CV_32FC3);
        std::vector<cv::Mat> maskChannels(3, maskFloat);
        cv::Mat mask3;
        cv::merge(maskChannels, mask3);

        accumulated(localBounds) += imageFloat.mul(mask3);
        weights(localBounds) += maskFloat;
    }

    cv::Mat validMask;
    cv::compare(weights, 0.001f, validMask, cv::CMP_GT);

    cv::Mat safeWeights = weights.clone();
    safeWeights.setTo(1.0f, ~validMask);

    cv::Mat weights3;
    cv::merge(std::vector<cv::Mat>(3, safeWeights), weights3);

    cv::Mat normalized;
    cv::divide(accumulated, weights3, normalized);

    cv::Mat resultRoi = result(normalizeBounds);
    normalized.convertTo(resultRoi, CV_8UC3);
    resultRoi.setTo(cv::Scalar(0, 0, 0), ~validMask);

    fillCenterGap(result);
    overlayCenterVehicle(result);
    return result;
}

cv::Mat AvmStitcher::stitchRois(const std::array<cv::Mat, cameraRoleCount()> &birdViewRois)
{
    cv::Mat result = cv::Mat::zeros(outputSize, CV_8UC3);
    const cv::Rect normalizeBounds = cachedTargetUnionBounds() & cv::Rect(0, 0, outputWidth, outputHeight);
    if (normalizeBounds.empty()) {
        cv::rectangle(result, cv::Rect(350, 450, 200, 300), cv::Scalar(20, 24, 32), cv::FILLED);
        return result;
    }

    cv::Mat accumulated = cv::Mat::zeros(normalizeBounds.size(), CV_32FC3);
    const std::array<cv::Mat, cameraRoleCount()> &normalizedMasks = cachedNormalizedRoiMasks3();

    for (int roleIndex = 0; roleIndex < cameraRoleCount(); ++roleIndex) {
        const CameraRole role = static_cast<CameraRole>(roleIndex);
        const cv::Mat &birdViewRoi = birdViewRois[roleIndex];
        if (birdViewRoi.empty())
            continue;

        const cv::Rect bounds = cachedTargetBounds(role) & cv::Rect(0, 0, outputWidth, outputHeight);
        if (bounds.empty())
            continue;

        const cv::Rect localBounds(bounds.x - normalizeBounds.x, bounds.y - normalizeBounds.y, bounds.width, bounds.height);

        cv::Mat imageFloat;
        birdViewRoi.convertTo(imageFloat, CV_32FC3);
        accumulated(localBounds) += imageFloat.mul(normalizedMasks[roleIndex]);
    }

    cv::Mat resultRoi = result(normalizeBounds);
    accumulated.convertTo(resultRoi, CV_8UC3);

    fillCenterGap(result);
    overlayCenterVehicle(result);
    return result;
}

} // namespace view360::avm