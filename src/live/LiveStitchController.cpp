#include "LiveStitchController.h"

#include "../avm/AvmStitcher.h"
#include "../avm/CameraFeed.h"
#include "../avm/ImageConversion.h"

#include <QCameraDevice>
#include <QDir>
#include <QFile>
#include <QTextStream>

#include <opencv2/imgproc.hpp>

namespace {

const QStringList roleNames = {QStringLiteral("Front"), QStringLiteral("Right"), QStringLiteral("Back"), QStringLiteral("Left")};

bool validRole(int roleIndex)
{
    return roleIndex >= 0 && roleIndex < view360::avm::cameraRoleCount();
}

QString calibrationFilePath()
{
    return QDir(QDir::currentPath()).filePath(QStringLiteral("calibration/view360_calibration.txt"));
}

QString fisheyeCalibrationFilePath()
{
    return QDir(QDir::currentPath()).filePath(QStringLiteral("calibration/view360_fisheye_calibration.txt"));
}

cv::Mat matFromValues(const QStringList &parts, int offset, int rows, int columns)
{
    if (parts.size() < offset + rows * columns)
        return {};

    cv::Mat matrix(rows, columns, CV_64F);
    for (int index = 0; index < rows * columns; ++index) {
        bool ok = false;
        const double value = parts[offset + index].toDouble(&ok);
        if (!ok)
            return {};
        matrix.at<double>(index / columns, index % columns) = value;
    }
    return matrix;
}

} // namespace

LiveStitchController::LiveStitchController(QObject *parent)
    : QObject(parent)
{
    m_renderTimer.setInterval(0);
    connect(&m_renderTimer, &QTimer::timeout, this, &LiveStitchController::renderNextFrame);
    setStatus(QStringLiteral("Ready."));
}

LiveStitchController::~LiveStitchController()
{
    stop();
}

bool LiveStitchController::running() const
{
    return m_running;
}

QString LiveStitchController::status() const
{
    return m_status;
}

double LiveStitchController::fps() const
{
    return m_fps;
}

QImage LiveStitchController::currentFrame() const
{
    return m_currentFrame;
}

void LiveStitchController::start()
{
    if (m_running)
        return;

    if (!loadFisheyeCalibration() || !loadCalibration() || !setupFeeds())
        return;

    for (const auto &feed : m_feeds)
        feed->start();

    m_framesSinceFpsUpdate = 0;
    m_fps = 0.0;
    m_fpsTimer.restart();
    setRunning(true);
    setStatus(QStringLiteral("Running live stitch."));
    emit fpsChanged();
    m_renderTimer.start();
}

void LiveStitchController::stop()
{
    if (!m_running && !m_renderTimer.isActive())
        return;

    m_renderTimer.stop();
    for (const auto &feed : m_feeds) {
        if (feed)
            feed->stop();
    }
    setRunning(false);
    setStatus(QStringLiteral("Stopped."));
}

bool LiveStitchController::loadCalibration()
{
    QFile file(calibrationFilePath());
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        setStatus(QStringLiteral("Missing calibration file: %1").arg(calibrationFilePath()));
        return false;
    }

    for (auto &calibration : m_calibrations) {
        calibration.normalizedPoints.clear();
        calibration.imageSize = {};
        calibration.homography.release();
    }
    for (cv::Size &size : m_homographySizes)
        size = {};

    QTextStream stream(&file);
    if (stream.readLine().trimmed() != QStringLiteral("View360Calibration 3")) {
        setStatus(QStringLiteral("Calibration file must be View360Calibration 3."));
        return false;
    }

    int currentRole = -1;
    while (!stream.atEnd()) {
        const QString line = stream.readLine().trimmed();
        if (line.isEmpty() || line.startsWith(QLatin1Char('#')))
            continue;

        const QStringList parts = line.split(QLatin1Char(' '), Qt::SkipEmptyParts);
        if (parts.isEmpty())
            continue;

        if (parts[0] == QStringLiteral("Role") && parts.size() >= 2) {
            currentRole = roleNames.indexOf(parts[1]);
        } else if (parts[0] == QStringLiteral("CameraId") && validRole(currentRole)) {
            m_cameraIds[currentRole] = parts.mid(1).join(QLatin1Char(' '));
        } else if (parts[0] == QStringLiteral("EndRole")) {
            currentRole = -1;
        } else if (validRole(currentRole) && parts.size() >= 2) {
            bool xOk = false;
            bool yOk = false;
            const double x = parts[0].toDouble(&xOk);
            const double y = parts[1].toDouble(&yOk);
            if (xOk && yOk && m_calibrations[currentRole].normalizedPoints.size() < 8)
                m_calibrations[currentRole].normalizedPoints.emplace_back(static_cast<float>(x), static_cast<float>(y));
        }
    }

    for (int roleIndex = 0; roleIndex < view360::avm::cameraRoleCount(); ++roleIndex) {
        if (m_cameraIds[roleIndex].isEmpty() || !m_calibrations[roleIndex].isComplete()) {
            setStatus(QStringLiteral("Role %1 is not fully calibrated.").arg(roleNames[roleIndex]));
            return false;
        }
    }
    return true;
}

bool LiveStitchController::loadFisheyeCalibration()
{
    QFile file(fisheyeCalibrationFilePath());
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        setStatus(QStringLiteral("Missing fisheye calibration file: %1").arg(fisheyeCalibrationFilePath()));
        return false;
    }

    QTextStream stream(&file);
    if (stream.readLine().trimmed() != QStringLiteral("View360FisheyeCalibration 1")) {
        setStatus(QStringLiteral("Fisheye calibration file format is not supported."));
        return false;
    }

    int currentRole = -1;
    bool calibrated = false;
    cv::Size imageSize;
    cv::Mat cameraMatrix;
    cv::Mat distortionCoefficients;

    auto finishRole = [&]() {
        if (!validRole(currentRole))
            return;
        if (calibrated && !imageSize.empty() && !cameraMatrix.empty() && !distortionCoefficients.empty())
            m_undistorters[currentRole].setCalibration(imageSize, cameraMatrix, distortionCoefficients);
    };

    while (!stream.atEnd()) {
        const QString line = stream.readLine().trimmed();
        if (line.isEmpty() || line.startsWith(QLatin1Char('#')))
            continue;

        const QStringList parts = line.split(QLatin1Char(' '), Qt::SkipEmptyParts);
        if (parts.isEmpty())
            continue;

        if (parts[0] == QStringLiteral("Role") && parts.size() >= 2) {
            finishRole();
            currentRole = roleNames.indexOf(parts[1]);
            calibrated = false;
            imageSize = {};
            cameraMatrix.release();
            distortionCoefficients.release();
        } else if (parts[0] == QStringLiteral("Calibrated") && parts.size() >= 2) {
            calibrated = parts[1].toInt() != 0;
        } else if (parts[0] == QStringLiteral("ImageSize") && parts.size() >= 3) {
            imageSize = cv::Size(parts[1].toInt(), parts[2].toInt());
        } else if (parts[0] == QStringLiteral("K")) {
            cameraMatrix = matFromValues(parts, 1, 3, 3);
        } else if (parts[0] == QStringLiteral("D")) {
            distortionCoefficients = matFromValues(parts, 1, 4, 1);
        } else if (parts[0] == QStringLiteral("EndRole")) {
            finishRole();
            currentRole = -1;
        }
    }
    finishRole();
    return true;
}

bool LiveStitchController::setupFeeds()
{
    const QList<QCameraDevice> cameras = m_mediaDevices.videoInputs();
    for (int roleIndex = 0; roleIndex < view360::avm::cameraRoleCount(); ++roleIndex) {
        auto cameraIt = std::find_if(cameras.cbegin(), cameras.cend(), [this, roleIndex](const QCameraDevice &camera) {
            return QString::fromUtf8(camera.id()) == m_cameraIds[roleIndex];
        });
        if (cameraIt == cameras.cend()) {
            setStatus(QStringLiteral("Camera for %1 is not available.").arg(roleNames[roleIndex]));
            return false;
        }

        if (!m_feeds[roleIndex])
            m_feeds[roleIndex] = std::make_unique<view360::avm::CameraFeed>(this);
        m_feeds[roleIndex]->setDevice(*cameraIt);
    }
    return true;
}

void LiveStitchController::renderNextFrame()
{
    if (m_rendering)
        return;

    m_rendering = true;
    std::array<cv::Mat, view360::avm::cameraRoleCount()> birdViews;

    for (int roleIndex = 0; roleIndex < view360::avm::cameraRoleCount(); ++roleIndex) {
        const QImage frame = m_feeds[roleIndex]->latestFrameImage();
        if (frame.isNull()) {
            m_rendering = false;
            setStatus(QStringLiteral("Waiting for camera frames..."));
            return;
        }

        const cv::Mat rawFrame = view360::avm::qImageToMat(frame.convertToFormat(QImage::Format_RGB888));
        const cv::Mat undistortedFrame = m_undistorters[roleIndex].undistort(rawFrame);
        if (undistortedFrame.empty()) {
            m_rendering = false;
            setStatus(QStringLiteral("Could not undistort %1 frame.").arg(roleNames[roleIndex]));
            return;
        }

        view360::avm::CameraCalibration &calibration = m_calibrations[roleIndex];
        if (m_homographySizes[roleIndex] != undistortedFrame.size() || calibration.homography.empty()) {
            calibration.imageSize = undistortedFrame.size();
            calibration.homography = view360::avm::AvmStitcher::computeHomography(static_cast<view360::avm::CameraRole>(roleIndex), calibration);
            m_homographySizes[roleIndex] = undistortedFrame.size();
        }

        birdViews[roleIndex] = view360::avm::AvmStitcher::warpCamera(
            static_cast<view360::avm::CameraRole>(roleIndex), undistortedFrame, calibration.homography);
        if (birdViews[roleIndex].empty()) {
            m_rendering = false;
            setStatus(QStringLiteral("Could not warp %1 frame.").arg(roleNames[roleIndex]));
            return;
        }
    }

    const cv::Mat stitched = view360::avm::AvmStitcher::stitch(birdViews);
    if (!stitched.empty()) {
        m_currentFrame = view360::avm::matToQImage(stitched);
        emit frameReady();
        updateFps();
        setStatus(QStringLiteral("Running live stitch."));
    }
    m_rendering = false;
}

void LiveStitchController::setStatus(const QString &status)
{
    if (m_status == status)
        return;
    m_status = status;
    emit statusChanged();
}

void LiveStitchController::setRunning(bool running)
{
    if (m_running == running)
        return;
    m_running = running;
    emit runningChanged();
}

void LiveStitchController::updateFps()
{
    ++m_framesSinceFpsUpdate;
    const qint64 elapsed = m_fpsTimer.elapsed();
    if (elapsed < 500)
        return;

    m_fps = 1000.0 * static_cast<double>(m_framesSinceFpsUpdate) / static_cast<double>(elapsed);
    m_framesSinceFpsUpdate = 0;
    m_fpsTimer.restart();
    emit fpsChanged();
}