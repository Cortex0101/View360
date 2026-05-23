#pragma once

#include "AvmTypes.h"

#include <opencv2/core.hpp>

#include <array>

namespace view360::avm {

class AvmStitcher
{
public:
    static std::vector<cv::Point2f> targetPoints(CameraRole role);
    static cv::Rect targetBounds(CameraRole role);
    static cv::Size birdViewSize(CameraRole role);
    static cv::Mat computeHomography(CameraRole role, const CameraCalibration &calibration);
    static cv::Mat warpCamera(CameraRole role, const cv::Mat &undistortedImage, const cv::Mat &homography);
    static cv::Mat stitch(const std::array<cv::Mat, cameraRoleCount()> &birdViews);
    static cv::Mat stitchRois(const std::array<cv::Mat, cameraRoleCount()> &birdViewRois);
};

} // namespace view360::avm