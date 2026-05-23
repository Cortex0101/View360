#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <vector>

namespace view360::avm {

enum class CameraRole {
    Front = 0,
    Right,
    Back,
    Left,
    Count
};

constexpr int cameraRoleCount()
{
    return static_cast<int>(CameraRole::Count);
}

struct CameraCalibration {
    std::vector<cv::Point2f> normalizedPoints;
    cv::Size imageSize;
    cv::Mat homography;

    bool isComplete() const
    {
        return normalizedPoints.size() == 8;
    }
};

using CalibrationSet = std::array<CameraCalibration, cameraRoleCount()>;

} // namespace view360::avm