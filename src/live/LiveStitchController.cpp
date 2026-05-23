#include "LiveStitchController.h"

#include "../avm/AvmStitcher.h"
#include "../avm/CameraFeed.h"
#include "../avm/ImageConversion.h"

#include <QCameraDevice>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QTextStream>

#include <opencv2/imgproc.hpp>

#include <future>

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

struct ProcessedRoleFrame {
    cv::Mat birdView;
    QString error;
#ifdef ENABLE_PROFILE_DEBUG
    double convertMs = 0.0;
    double undistortMs = 0.0;
    double homographyMs = 0.0;
    double warpMs = 0.0;
#endif
};

#ifdef ENABLE_PROFILE_DEBUG
double elapsedMs(const QElapsedTimer &timer)
{
    return static_cast<double>(timer.nsecsElapsed()) / 1000000.0;
}
#endif

bool buildFusedUndistortWarpMaps(const cv::Mat &homography, const cv::Rect &bounds, const cv::Mat &undistortMapX, const cv::Mat &undistortMapY, cv::Mat &fusedMapX, cv::Mat &fusedMapY)
{
    if (homography.empty() || bounds.empty() || undistortMapX.empty() || undistortMapY.empty())
        return false;

    cv::Mat inverseHomography;
    if (!cv::invert(homography, inverseHomography))
        return false;

    inverseHomography.convertTo(inverseHomography, CV_64F);

    cv::Mat undistortedX(bounds.size(), CV_32FC1);
    cv::Mat undistortedY(bounds.size(), CV_32FC1);
    for (int y = 0; y < bounds.height; ++y) {
        float *rowX = undistortedX.ptr<float>(y);
        float *rowY = undistortedY.ptr<float>(y);
        const double birdY = static_cast<double>(bounds.y + y);
        for (int x = 0; x < bounds.width; ++x) {
            const double birdX = static_cast<double>(bounds.x + x);
            const double denominator = inverseHomography.at<double>(2, 0) * birdX
                + inverseHomography.at<double>(2, 1) * birdY
                + inverseHomography.at<double>(2, 2);
            if (std::abs(denominator) < 1.0e-9) {
                rowX[x] = -1.0f;
                rowY[x] = -1.0f;
                continue;
            }

            rowX[x] = static_cast<float>((inverseHomography.at<double>(0, 0) * birdX
                + inverseHomography.at<double>(0, 1) * birdY
                + inverseHomography.at<double>(0, 2)) / denominator);
            rowY[x] = static_cast<float>((inverseHomography.at<double>(1, 0) * birdX
                + inverseHomography.at<double>(1, 1) * birdY
                + inverseHomography.at<double>(1, 2)) / denominator);
        }
    }

    cv::remap(undistortMapX, fusedMapX, undistortedX, undistortedY, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(-1.0f));
    cv::remap(undistortMapY, fusedMapY, undistortedX, undistortedY, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(-1.0f));
    return true;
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

QString LiveStitchController::profileSummary() const
{
    return m_profileSummary;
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
#ifdef ENABLE_PROFILE_DEBUG
    m_profileTotals = {};
    m_profileFrameCount = 0;
    m_profileSummary.clear();
    emit profileSummaryChanged();
#endif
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
    for (LiveWarpCache &cache : m_liveWarpCaches)
        cache = {};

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
#ifdef ENABLE_PROFILE_DEBUG
    ProfileFrameTimes profileTimes;
    QElapsedTimer frameTimer;
    frameTimer.start();
    QElapsedTimer stageTimer;
    stageTimer.start();
#endif
    std::array<QImage, view360::avm::cameraRoleCount()> frames;

    for (int roleIndex = 0; roleIndex < view360::avm::cameraRoleCount(); ++roleIndex) {
        frames[roleIndex] = m_feeds[roleIndex]->latestFrameImage();
        if (frames[roleIndex].isNull()) {
            m_rendering = false;
            setStatus(QStringLiteral("Waiting for camera frames..."));
            return;
        }
    }
#ifdef ENABLE_PROFILE_DEBUG
    profileTimes.grabMs = elapsedMs(stageTimer);
    stageTimer.restart();
#endif

    std::array<std::future<ProcessedRoleFrame>, view360::avm::cameraRoleCount()> futures;
    for (int roleIndex = 0; roleIndex < view360::avm::cameraRoleCount(); ++roleIndex) {
        futures[roleIndex] = std::async(std::launch::async, [this, roleIndex, frame = frames[roleIndex]]() -> ProcessedRoleFrame {
#ifdef ENABLE_PROFILE_DEBUG
            ProcessedRoleFrame result;
            QElapsedTimer roleTimer;
            roleTimer.start();
#endif
            const cv::Mat rawFrame = view360::avm::qImageToMat(frame.convertToFormat(QImage::Format_RGB888));
#ifdef ENABLE_PROFILE_DEBUG
            result.convertMs = elapsedMs(roleTimer);
            roleTimer.restart();
#endif
            m_undistorters[roleIndex].prepareMap(rawFrame.size());
            const cv::Size undistortedSize = m_undistorters[roleIndex].outputSize();
            if (undistortedSize.empty())
#ifdef ENABLE_PROFILE_DEBUG
                return {{}, QStringLiteral("Could not prepare %1 undistort map.").arg(roleNames[roleIndex]), result.convertMs, elapsedMs(roleTimer), 0.0, 0.0};
#else
                return {{}, QStringLiteral("Could not prepare %1 undistort map.").arg(roleNames[roleIndex])};
#endif
#ifdef ENABLE_PROFILE_DEBUG
            result.undistortMs = elapsedMs(roleTimer);
            roleTimer.restart();
#endif

            view360::avm::CameraCalibration &calibration = m_calibrations[roleIndex];
            if (m_homographySizes[roleIndex] != undistortedSize || calibration.homography.empty()) {
                calibration.imageSize = undistortedSize;
                calibration.homography = view360::avm::AvmStitcher::computeHomography(static_cast<view360::avm::CameraRole>(roleIndex), calibration);
                m_homographySizes[roleIndex] = undistortedSize;
                m_liveWarpCaches[roleIndex] = {};
            }
#ifdef ENABLE_PROFILE_DEBUG
            result.homographyMs = elapsedMs(roleTimer);
            roleTimer.restart();
#endif

            const view360::avm::CameraRole role = static_cast<view360::avm::CameraRole>(roleIndex);
            LiveWarpCache &cache = m_liveWarpCaches[roleIndex];
            if (cache.inputSize != rawFrame.size() || cache.fusedMapX.empty() || cache.fusedMapY.empty()) {
                cache.inputSize = rawFrame.size();
                cache.bounds = view360::avm::AvmStitcher::targetBounds(role) & cv::Rect(0, 0,
                    view360::avm::AvmStitcher::birdViewSize(role).width,
                    view360::avm::AvmStitcher::birdViewSize(role).height);
                cache.homography = calibration.homography.clone();
                if (!buildFusedUndistortWarpMaps(cache.homography, cache.bounds, m_undistorters[roleIndex].mapX(), m_undistorters[roleIndex].mapY(), cache.fusedMapX, cache.fusedMapY))
#ifdef ENABLE_PROFILE_DEBUG
                    return {{}, QStringLiteral("Could not build %1 live remap.").arg(roleNames[roleIndex]), result.convertMs, result.undistortMs, result.homographyMs, elapsedMs(roleTimer)};
#else
                    return {{}, QStringLiteral("Could not build %1 live remap.").arg(roleNames[roleIndex])};
#endif
            }

            cv::Mat birdView;
            cv::remap(rawFrame, birdView, cache.fusedMapX, cache.fusedMapY, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
            if (birdView.empty())
#ifdef ENABLE_PROFILE_DEBUG
                return {{}, QStringLiteral("Could not warp %1 frame.").arg(roleNames[roleIndex]), result.convertMs, result.undistortMs, result.homographyMs, elapsedMs(roleTimer)};
#else
                return {{}, QStringLiteral("Could not warp %1 frame.").arg(roleNames[roleIndex])};
#endif

#ifdef ENABLE_PROFILE_DEBUG
            result.warpMs = elapsedMs(roleTimer);
            result.birdView = birdView;
            return result;
#else
            return {birdView, {}};
#endif
        });
    }

    std::array<cv::Mat, view360::avm::cameraRoleCount()> birdViews;
    for (int roleIndex = 0; roleIndex < view360::avm::cameraRoleCount(); ++roleIndex) {
        ProcessedRoleFrame processed = futures[roleIndex].get();
        if (!processed.error.isEmpty()) {
            m_rendering = false;
            setStatus(processed.error);
            return;
        }
        birdViews[roleIndex] = processed.birdView;
#ifdef ENABLE_PROFILE_DEBUG
        profileTimes.convertMs += processed.convertMs;
        profileTimes.undistortMs += processed.undistortMs;
        profileTimes.homographyMs += processed.homographyMs;
        profileTimes.warpMs += processed.warpMs;
#endif
    }
#ifdef ENABLE_PROFILE_DEBUG
    profileTimes.cameraWallMs = elapsedMs(stageTimer);
#endif

#ifdef ENABLE_PROFILE_DEBUG
    stageTimer.restart();
#endif
    const cv::Mat stitched = view360::avm::AvmStitcher::stitchRois(birdViews);
#ifdef ENABLE_PROFILE_DEBUG
    profileTimes.stitchMs = elapsedMs(stageTimer);
#endif
    if (!stitched.empty()) {
#ifdef ENABLE_PROFILE_DEBUG
        stageTimer.restart();
#endif
        m_currentFrame = view360::avm::matToQImage(stitched);
#ifdef ENABLE_PROFILE_DEBUG
        profileTimes.qImageMs = elapsedMs(stageTimer);
        profileTimes.totalMs = elapsedMs(frameTimer);
        recordProfileFrame(profileTimes);
#endif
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

#ifdef ENABLE_PROFILE_DEBUG
void LiveStitchController::recordProfileFrame(const ProfileFrameTimes &times)
{
    m_profileTotals.grabMs += times.grabMs;
    m_profileTotals.convertMs += times.convertMs;
    m_profileTotals.undistortMs += times.undistortMs;
    m_profileTotals.homographyMs += times.homographyMs;
    m_profileTotals.warpMs += times.warpMs;
    m_profileTotals.cameraWallMs += times.cameraWallMs;
    m_profileTotals.stitchMs += times.stitchMs;
    m_profileTotals.qImageMs += times.qImageMs;
    m_profileTotals.totalMs += times.totalMs;
    ++m_profileFrameCount;

    constexpr int profileWindowFrames = 30;
    if (m_profileFrameCount < profileWindowFrames)
        return;

    ProfileFrameTimes average;
    const double divisor = static_cast<double>(m_profileFrameCount);
    average.grabMs = m_profileTotals.grabMs / divisor;
    average.convertMs = m_profileTotals.convertMs / divisor;
    average.undistortMs = m_profileTotals.undistortMs / divisor;
    average.homographyMs = m_profileTotals.homographyMs / divisor;
    average.warpMs = m_profileTotals.warpMs / divisor;
    average.cameraWallMs = m_profileTotals.cameraWallMs / divisor;
    average.stitchMs = m_profileTotals.stitchMs / divisor;
    average.qImageMs = m_profileTotals.qImageMs / divisor;
    average.totalMs = m_profileTotals.totalMs / divisor;

    m_profileSummary = QStringLiteral("profile avg ms: grab %1 | camera wall %2 | convert-sum %3 | undistort-sum %4 | homography-sum %5 | warp-sum %6 | stitch %7 | qimage %8 | total %9")
        .arg(average.grabMs, 0, 'f', 1)
        .arg(average.cameraWallMs, 0, 'f', 1)
        .arg(average.convertMs, 0, 'f', 1)
        .arg(average.undistortMs, 0, 'f', 1)
        .arg(average.homographyMs, 0, 'f', 1)
        .arg(average.warpMs, 0, 'f', 1)
        .arg(average.stitchMs, 0, 'f', 1)
        .arg(average.qImageMs, 0, 'f', 1)
        .arg(average.totalMs, 0, 'f', 1);
    qDebug().noquote() << m_profileSummary;
    emit profileSummaryChanged();

    m_profileTotals = {};
    m_profileFrameCount = 0;
}
#endif