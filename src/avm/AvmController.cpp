#include "AvmController.h"

#include "AvmStitcher.h"
#include "CameraFeed.h"
#include "ImageConversion.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <QCameraDevice>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QFile>
#include <QSettings>
#include <QStandardPaths>
#include <QTextStream>
#include <QUrl>

namespace {

constexpr int requiredCalibrationPoints = 8;
constexpr int requiredLensCalibrationSamples = 10;
const QStringList roleNames = {QStringLiteral("Front"), QStringLiteral("Right"), QStringLiteral("Back"), QStringLiteral("Left")};

QString roleFileStem(int roleIndex)
{
    return roleNames[roleIndex].toLower();
}

QString sizeText(const cv::Mat &image)
{
    if (image.empty())
        return QStringLiteral("empty");

    return QStringLiteral("%1x%2 channels=%3 type=%4")
        .arg(image.cols)
        .arg(image.rows)
        .arg(image.channels())
        .arg(image.type());
}

QString matrixText(const cv::Mat &matrix)
{
    if (matrix.empty())
        return QStringLiteral("empty");

    QStringList rows;
    for (int y = 0; y < matrix.rows; ++y) {
        QStringList values;
        for (int x = 0; x < matrix.cols; ++x)
            values.append(QString::number(matrix.at<double>(y, x), 'g', 12));
        rows.append(QStringLiteral("  [%1]").arg(values.join(QStringLiteral(", "))));
    }
    return rows.join(QLatin1Char('\n'));
}

std::vector<cv::Point3f> checkerboardObjectPoints(int columns, int rows)
{
    std::vector<cv::Point3f> points;
    points.reserve(columns * rows);
    for (int y = 0; y < rows; ++y) {
        for (int x = 0; x < columns; ++x)
            points.emplace_back(static_cast<float>(x), static_cast<float>(y), 0.0f);
    }
    return points;
}

QString matRowText(const cv::Mat &matrix)
{
    cv::Mat doubleMatrix;
    matrix.reshape(1, 1).convertTo(doubleMatrix, CV_64F);

    QStringList values;
    for (int x = 0; x < doubleMatrix.cols; ++x)
        values.append(QString::number(doubleMatrix.at<double>(0, x), 'g', 17));
    return values.join(QLatin1Char(' '));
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

void drawPointLabels(cv::Mat &image, const std::vector<cv::Point2f> &points)
{
    for (int pointIndex = 0; pointIndex < static_cast<int>(points.size()); ++pointIndex) {
        const cv::Point center(cvRound(points[pointIndex].x), cvRound(points[pointIndex].y));
        cv::circle(image, center, 8, cv::Scalar(0, 120, 255), cv::FILLED, cv::LINE_AA);
        cv::circle(image, center, 9, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
        cv::putText(
            image,
            std::to_string(pointIndex + 1),
            center + cv::Point(10, -10),
            cv::FONT_HERSHEY_SIMPLEX,
            0.6,
            cv::Scalar(255, 255, 255),
            2,
            cv::LINE_AA);
        cv::putText(
            image,
            std::to_string(pointIndex + 1),
            center + cv::Point(10, -10),
            cv::FONT_HERSHEY_SIMPLEX,
            0.6,
            cv::Scalar(0, 0, 0),
            1,
            cv::LINE_AA);
    }
}

} // namespace

AvmController::AvmController(QObject *parent)
    : QObject(parent)
{
    connect(&m_mediaDevices, &QMediaDevices::videoInputsChanged, this, &AvmController::refreshAvailableCameras);
    refreshAvailableCameras();
    loadAssignments();
    loadFisheyeCalibration();
    loadCalibration();
}

AvmController::~AvmController() = default;

QStringList AvmController::cameraRoles() const
{
    return roleNames;
}

QStringList AvmController::availableCameraDescriptions() const
{
    return m_availableCameraDescriptions;
}

bool AvmController::calibrationComplete() const
{
    for (const QVector<QPointF> &points : m_points) {
        if (points.size() != requiredCalibrationPoints)
            return false;
    }

    return true;
}

int AvmController::calibrationRevision() const
{
    return m_calibrationRevision;
}

QString AvmController::calibrationSummary() const
{
    QStringList parts;
    for (int roleIndex = 0; roleIndex < roleNames.size(); ++roleIndex)
        parts.append(QStringLiteral("%1 %2/%3").arg(roleNames[roleIndex]).arg(m_points[roleIndex].size()).arg(requiredCalibrationPoints));

    return parts.join(QStringLiteral(" | "));
}

QString AvmController::deviceAssignmentSummary() const
{
    QStringList parts;
    for (int roleIndex = 0; roleIndex < roleNames.size(); ++roleIndex)
        parts.append(QStringLiteral("%1: %2").arg(roleNames[roleIndex], selectedCameraDescriptionForRole(roleIndex)));

    return parts.join(QStringLiteral(" | "));
}

QString AvmController::snapshotStatus() const
{
    return m_snapshotStatus;
}

QString AvmController::stitchedImageUrl() const
{
    return m_stitchedImageUrl;
}

QString AvmController::stitchStatus() const
{
    return m_stitchStatus;
}

QString AvmController::calibrationFilePath() const
{
    return QDir(QDir::currentPath()).filePath(QStringLiteral("calibration/view360_calibration.txt"));
}

QString AvmController::fisheyeCalibrationFilePath() const
{
    return QDir(QDir::currentPath()).filePath(QStringLiteral("calibration/view360_fisheye_calibration.txt"));
}

QString AvmController::fisheyeCalibrationSummary() const
{
    QStringList parts;
    for (int roleIndex = 0; roleIndex < roleNames.size(); ++roleIndex) {
        const QString state = m_fisheyeCalibrated[roleIndex]
            ? QStringLiteral("calibrated rms %1").arg(m_fisheyeRms[roleIndex], 0, 'f', 3)
            : QStringLiteral("%1/%2 samples").arg(m_fisheyeImagePoints[roleIndex].size()).arg(requiredLensCalibrationSamples);
        parts.append(QStringLiteral("%1: %2").arg(roleNames[roleIndex], state));
    }
    return parts.join(QStringLiteral(" | "));
}

int AvmController::fisheyeCheckerboardColumns() const
{
    return m_fisheyeCheckerboardColumns;
}

void AvmController::setFisheyeCheckerboardColumns(int columns)
{
    const int boundedColumns = qBound(3, columns, 30);
    if (m_fisheyeCheckerboardColumns == boundedColumns)
        return;

    m_fisheyeCheckerboardColumns = boundedColumns;
    for (auto &samples : m_fisheyeImagePoints)
        samples.clear();
    emit fisheyeCalibrationChanged();
}

int AvmController::fisheyeCheckerboardRows() const
{
    return m_fisheyeCheckerboardRows;
}

void AvmController::setFisheyeCheckerboardRows(int rows)
{
    const int boundedRows = qBound(3, rows, 30);
    if (m_fisheyeCheckerboardRows == boundedRows)
        return;

    m_fisheyeCheckerboardRows = boundedRows;
    for (auto &samples : m_fisheyeImagePoints)
        samples.clear();
    emit fisheyeCalibrationChanged();
}

bool AvmController::debugOutputEnabled() const
{
    return m_debugOutputEnabled;
}

void AvmController::setDebugOutputEnabled(bool enabled)
{
    if (m_debugOutputEnabled == enabled)
        return;

    m_debugOutputEnabled = enabled;
    emit debugOutputChanged();
}

QString AvmController::debugInfoFolder() const
{
    return debugInfoFolderPath();
}

int AvmController::requiredPointCount() const
{
    return requiredCalibrationPoints;
}

QString AvmController::roleName(int roleIndex) const
{
    if (!validRoleIndex(roleIndex))
        return {};

    return roleNames[roleIndex];
}

int AvmController::pointCount(int roleIndex) const
{
    if (!validRoleIndex(roleIndex))
        return 0;

    return m_points[roleIndex].size();
}

bool AvmController::roleCalibrated(int roleIndex) const
{
    return pointCount(roleIndex) == requiredCalibrationPoints;
}

int AvmController::selectedCameraIndexForRole(int roleIndex) const
{
    if (!validRoleIndex(roleIndex) || m_selectedCameraIds[roleIndex].isEmpty())
        return -1;

    const QList<QCameraDevice> cameras = m_mediaDevices.videoInputs();
    for (int cameraIndex = 0; cameraIndex < cameras.size(); ++cameraIndex) {
        if (QString::fromUtf8(cameras[cameraIndex].id()) == m_selectedCameraIds[roleIndex])
            return cameraIndex;
    }

    return -1;
}

void AvmController::setSelectedCameraIndexForRole(int roleIndex, int cameraIndex)
{
    if (!validRoleIndex(roleIndex))
        return;

    const QList<QCameraDevice> cameras = m_mediaDevices.videoInputs();
    const QString nextCameraId = cameraIndex >= 0 && cameraIndex < cameras.size()
        ? QString::fromUtf8(cameras[cameraIndex].id())
        : QString();

    if (m_selectedCameraIds[roleIndex] == nextCameraId)
        return;

    m_selectedCameraIds[roleIndex] = nextCameraId;
    if (m_feeds[roleIndex])
        m_feeds[roleIndex]->clearDevice();
    m_snapshotUrls[roleIndex].clear();
    saveAssignments();
    emit snapshotsChanged();
    emit assignmentsChanged();
}

QString AvmController::selectedCameraDescriptionForRole(int roleIndex) const
{
    const int cameraIndex = selectedCameraIndexForRole(roleIndex);
    const QList<QCameraDevice> cameras = m_mediaDevices.videoInputs();
    if (cameraIndex < 0 || cameraIndex >= cameras.size())
        return QStringLiteral("Unassigned");

    return cameras[cameraIndex].description();
}

bool AvmController::startCameraForRole(int roleIndex)
{
    if (!ensureFeedForRole(roleIndex))
        return false;

    m_feeds[roleIndex]->start();
    m_snapshotStatus = QStringLiteral("Started %1 camera. Wait a moment, then capture a snapshot.").arg(roleName(roleIndex));
    emit snapshotsChanged();
    return true;
}

void AvmController::stopCameraForRole(int roleIndex)
{
    if (!validRoleIndex(roleIndex) || !m_feeds[roleIndex])
        return;

    m_feeds[roleIndex]->stop();
}

int AvmController::requiredFisheyeCalibrationSamples() const
{
    return requiredLensCalibrationSamples;
}

int AvmController::fisheyeCalibrationSampleCount(int roleIndex) const
{
    if (!validRoleIndex(roleIndex))
        return 0;

    return static_cast<int>(m_fisheyeImagePoints[roleIndex].size());
}

bool AvmController::fisheyeCalibrated(int roleIndex) const
{
    return validRoleIndex(roleIndex) && m_fisheyeCalibrated[roleIndex];
}

QString AvmController::captureFisheyeCalibrationSample(int roleIndex)
{
    if (!ensureFeedForRole(roleIndex)) {
        m_snapshotStatus = QStringLiteral("Assign a camera to %1 before capturing lens samples.").arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    const QImage frame = m_feeds[roleIndex]->captureFrame();
    if (frame.isNull()) {
        m_snapshotStatus = QStringLiteral("Could not capture a fresh lens sample for %1.").arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    const cv::Mat rawFrame = view360::avm::qImageToMat(frame.convertToFormat(QImage::Format_RGB888));
    if (rawFrame.empty()) {
        m_snapshotStatus = QStringLiteral("Could not convert lens sample for %1.").arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    const cv::Size patternSize(m_fisheyeCheckerboardColumns, m_fisheyeCheckerboardRows);
    cv::Mat gray;
    cv::cvtColor(rawFrame, gray, cv::COLOR_BGR2GRAY);

    std::vector<cv::Point2f> corners;
    bool found = cv::findChessboardCorners(
        gray,
        patternSize,
        corners,
        cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK);

    if (!found) {
        found = cv::findChessboardCorners(
            gray,
            patternSize,
            corners,
            cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
    }

    if (!found) {
        m_snapshotStatus = QStringLiteral("No %1x%2 checkerboard inner-corner pattern found for %3.")
            .arg(m_fisheyeCheckerboardColumns)
            .arg(m_fisheyeCheckerboardRows)
            .arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    cv::cornerSubPix(
        gray,
        corners,
        cv::Size(5, 5),
        cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.01));

    const cv::Size imageSize = rawFrame.size();
    if (!m_fisheyeImageSizes[roleIndex].empty() && m_fisheyeImageSizes[roleIndex] != imageSize) {
        m_fisheyeImagePoints[roleIndex].clear();
        m_snapshotStatus = QStringLiteral("Lens sample size changed for %1; cleared old samples.").arg(roleName(roleIndex));
    }

    m_fisheyeImageSizes[roleIndex] = imageSize;
    m_fisheyeImagePoints[roleIndex].push_back(corners);
    m_fisheyeCalibrated[roleIndex] = false;
    m_fisheyeRms[roleIndex] = 0.0;
    m_fisheyeCameraMatrices[roleIndex].release();
    m_fisheyeDistortionCoefficients[roleIndex].release();
    m_undistorters[roleIndex].clearCalibration();

    const QString samplePath = lensSampleFilePath(roleIndex);
    QDir().mkpath(QFileInfo(samplePath).absolutePath());
    cv::Mat samplePreview = rawFrame.clone();
    cv::drawChessboardCorners(samplePreview, patternSize, corners, found);
    cv::imwrite(samplePath.toStdString(), samplePreview);

    m_snapshotStatus = QStringLiteral("Captured lens sample %1/%2 for %3.")
        .arg(m_fisheyeImagePoints[roleIndex].size())
        .arg(requiredLensCalibrationSamples)
        .arg(roleName(roleIndex));
    emit snapshotsChanged();
    emit fisheyeCalibrationChanged();
    return QUrl::fromLocalFile(samplePath).toString() + QStringLiteral("?v=%1").arg(QDateTime::currentMSecsSinceEpoch());
}

void AvmController::calibrateFisheyeForRole(int roleIndex)
{
    if (!validRoleIndex(roleIndex))
        return;

    if (static_cast<int>(m_fisheyeImagePoints[roleIndex].size()) < requiredLensCalibrationSamples) {
        m_snapshotStatus = QStringLiteral("Capture at least %1 checkerboard samples for %2 first.")
            .arg(requiredLensCalibrationSamples)
            .arg(roleName(roleIndex));
        emit snapshotsChanged();
        return;
    }

    std::vector<std::vector<cv::Point3f>> objectPoints;
    objectPoints.reserve(m_fisheyeImagePoints[roleIndex].size());
    const std::vector<cv::Point3f> board = checkerboardObjectPoints(m_fisheyeCheckerboardColumns, m_fisheyeCheckerboardRows);
    for (size_t index = 0; index < m_fisheyeImagePoints[roleIndex].size(); ++index)
        objectPoints.push_back(board);

    cv::Mat cameraMatrix = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat distortionCoefficients = cv::Mat::zeros(4, 1, CV_64F);
    std::vector<cv::Mat> rotationVectors;
    std::vector<cv::Mat> translationVectors;

    try {
        const int flags = cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC | cv::fisheye::CALIB_CHECK_COND | cv::fisheye::CALIB_FIX_SKEW;
        const double rms = cv::fisheye::calibrate(
            objectPoints,
            m_fisheyeImagePoints[roleIndex],
            m_fisheyeImageSizes[roleIndex],
            cameraMatrix,
            distortionCoefficients,
            rotationVectors,
            translationVectors,
            flags,
            cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 100, 1e-6));

        m_undistorters[roleIndex].setCalibration(m_fisheyeImageSizes[roleIndex], cameraMatrix, distortionCoefficients);
        m_fisheyeCameraMatrices[roleIndex] = cameraMatrix.clone();
        m_fisheyeDistortionCoefficients[roleIndex] = distortionCoefficients.clone();
        m_fisheyeCalibrated[roleIndex] = true;
        m_fisheyeRms[roleIndex] = rms;
        saveFisheyeCalibration();
        m_snapshotStatus = QStringLiteral("Calibrated %1 fisheye lens from %2 samples. RMS: %3")
            .arg(roleName(roleIndex))
            .arg(m_fisheyeImagePoints[roleIndex].size())
            .arg(rms, 0, 'f', 4);
    } catch (const cv::Exception &error) {
        m_fisheyeCalibrated[roleIndex] = false;
        m_fisheyeRms[roleIndex] = 0.0;
        m_snapshotStatus = QStringLiteral("Could not calibrate %1 fisheye lens: %2")
            .arg(roleName(roleIndex), QString::fromLocal8Bit(error.what()));
    }

    emit snapshotsChanged();
    emit fisheyeCalibrationChanged();
}

void AvmController::clearFisheyeCalibrationSamples(int roleIndex)
{
    if (!validRoleIndex(roleIndex))
        return;

    m_fisheyeImagePoints[roleIndex].clear();
    m_fisheyeImageSizes[roleIndex] = {};
    m_snapshotStatus = QStringLiteral("Cleared lens samples for %1.").arg(roleName(roleIndex));
    emit snapshotsChanged();
    emit fisheyeCalibrationChanged();
}

void AvmController::resetFisheyeCalibration(int roleIndex)
{
    if (!validRoleIndex(roleIndex))
        return;

    m_fisheyeImagePoints[roleIndex].clear();
    m_fisheyeImageSizes[roleIndex] = {};
    m_fisheyeCalibrated[roleIndex] = false;
    m_fisheyeRms[roleIndex] = 0.0;
    m_fisheyeCameraMatrices[roleIndex].release();
    m_fisheyeDistortionCoefficients[roleIndex].release();
    m_undistorters[roleIndex].clearCalibration();
    saveFisheyeCalibration();
    m_snapshotStatus = QStringLiteral("Reset saved fisheye calibration for %1. The fallback model will be used until recalibrated.").arg(roleName(roleIndex));
    emit snapshotsChanged();
    emit fisheyeCalibrationChanged();
}

QString AvmController::captureCalibrationSnapshot(int roleIndex)
{
    if (!ensureFeedForRole(roleIndex)) {
        m_snapshotStatus = QStringLiteral("Assign a camera to %1 before capturing.").arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    const QImage frame = m_feeds[roleIndex]->captureFrame();
    if (frame.isNull()) {
        m_snapshotStatus = QStringLiteral("Could not capture a fresh frame for %1. Try Capture again.").arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    const QImage snapshot = frame.convertToFormat(QImage::Format_RGB888);
    if (snapshot.isNull()) {
        m_snapshotStatus = QStringLiteral("Could not create a snapshot for %1.").arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    const cv::Mat rawFrame = view360::avm::qImageToMat(snapshot);
    const cv::Mat undistortedFrame = m_undistorters[roleIndex].undistort(rawFrame);
    const QImage undistortedSnapshot = view360::avm::matToQImage(undistortedFrame);
    if (undistortedSnapshot.isNull()) {
        m_snapshotStatus = QStringLiteral("Could not fisheye-correct snapshot for %1.").arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    const QString path = snapshotFilePath(roleIndex);
    QDir().mkpath(QFileInfo(path).absolutePath());
    if (!undistortedSnapshot.save(path)) {
        m_snapshotStatus = QStringLiteral("Could not save snapshot for %1.").arg(roleName(roleIndex));
        emit snapshotsChanged();
        return {};
    }

    m_snapshotUrls[roleIndex] = QUrl::fromLocalFile(path).toString() + QStringLiteral("?v=%1").arg(QDateTime::currentMSecsSinceEpoch());
    m_feeds[roleIndex]->stop();
    m_snapshotStatus = QStringLiteral("Captured fisheye-corrected calibration snapshot for %1.").arg(roleName(roleIndex));
    emit snapshotsChanged();
    return m_snapshotUrls[roleIndex];
}

QString AvmController::snapshotUrlForRole(int roleIndex) const
{
    if (!validRoleIndex(roleIndex))
        return {};

    return m_snapshotUrls[roleIndex];
}

QString AvmController::buildStitchedSnapshotView()
{
    if (!calibrationComplete()) {
        m_stitchStatus = QStringLiteral("Calibrate all 4 cameras before building the stitched view.");
        emit stitchedViewChanged();
        return {};
    }

    const QString debugFolder = debugInfoFolderPath();
    QFile debugInfoFile(QDir(debugFolder).filePath(QStringLiteral("info.txt")));
    QTextStream debugStream;
    if (m_debugOutputEnabled) {
        QDir().mkpath(debugFolder);
        if (debugInfoFile.open(QIODevice::WriteOnly | QIODevice::Text)) {
            debugStream.setDevice(&debugInfoFile);
            debugStream << "View360 debug output\n";
            debugStream << "Generated " << QDateTime::currentDateTime().toString(Qt::ISODate) << "\n";
            debugStream << "Calibration file: " << calibrationFilePath() << "\n";
            debugStream << "Image space: undistorted/fisheye-corrected frames\n";
            debugStream << "Fisheye model: per-role OpenCV calibration when available, demo polynomial fallback otherwise\n";
            debugStream << "Point order: left_square_bottom_left left_square_top_left left_square_bottom_right left_square_top_right right_square_bottom_left right_square_top_left right_square_bottom_right right_square_top_right\n";
            const cv::Size canvasSize = view360::avm::AvmStitcher::birdViewSize(view360::avm::CameraRole::Front);
            debugStream << "Canvas: " << canvasSize.width << "x" << canvasSize.height << "\n";
            debugStream << "Blend mask: convex hull of each role's 8 target points with soft edge\n\n";
        }
    }

    std::array<cv::Mat, view360::avm::cameraRoleCount()> birdViews;
    for (int roleIndex = 0; roleIndex < roleNames.size(); ++roleIndex) {
        if (!ensureFeedForRole(roleIndex)) {
            m_stitchStatus = QStringLiteral("Assign a camera to %1 before building the preview.").arg(roleName(roleIndex));
            emit stitchedViewChanged();
            return {};
        }

        const QImage frame = m_feeds[roleIndex]->captureFrame();
        if (frame.isNull()) {
            m_stitchStatus = QStringLiteral("Could not capture a fresh frame for %1. Try Build Preview again.").arg(roleName(roleIndex));
            emit stitchedViewChanged();
            return {};
        }

        const cv::Mat rawFrameMat = view360::avm::qImageToMat(frame.convertToFormat(QImage::Format_RGB888));
        const cv::Mat frameMat = m_undistorters[roleIndex].undistort(rawFrameMat);
        if (frameMat.empty()) {
            m_stitchStatus = QStringLiteral("Could not fisheye-correct fresh frame for %1.").arg(roleName(roleIndex));
            emit stitchedViewChanged();
            return {};
        }

        if (m_debugOutputEnabled && !debugStream.device()) {
            m_stitchStatus = QStringLiteral("Could not write debug info to %1").arg(QDir(debugFolder).filePath(QStringLiteral("info.txt")));
            emit stitchedViewChanged();
            return {};
        }

        if (m_debugOutputEnabled) {
            cv::imwrite(QDir(debugFolder).filePath(QStringLiteral("%1_orig.png").arg(roleFileStem(roleIndex))).toStdString(), rawFrameMat);
            cv::imwrite(QDir(debugFolder).filePath(QStringLiteral("%1_undistorted.png").arg(roleFileStem(roleIndex))).toStdString(), frameMat);
        }

        view360::avm::CameraCalibration calibration;
        calibration.imageSize = frameMat.size();
        calibration.normalizedPoints.reserve(m_points[roleIndex].size());
        for (const QPointF &point : m_points[roleIndex])
            calibration.normalizedPoints.emplace_back(static_cast<float>(point.x()), static_cast<float>(point.y()));

        const auto role = static_cast<view360::avm::CameraRole>(roleIndex);
        const cv::Mat homography = view360::avm::AvmStitcher::computeHomography(role, calibration);
        const cv::Mat warped = view360::avm::AvmStitcher::warpCamera(role, frameMat, homography);
        if (warped.empty()) {
            m_stitchStatus = QStringLiteral("Could not warp %1 snapshot. Check the 8 selected points.").arg(roleName(roleIndex));
            emit stitchedViewChanged();
            return {};
        }

        if (m_debugOutputEnabled) {
            const std::vector<cv::Point2f> targetPoints = view360::avm::AvmStitcher::targetPoints(role);
            cv::imwrite(QDir(debugFolder).filePath(QStringLiteral("%1_bird.png").arg(roleFileStem(roleIndex))).toStdString(), warped);

            std::vector<cv::Point2f> sourcePoints;
            sourcePoints.reserve(m_points[roleIndex].size());
            for (const QPointF &point : m_points[roleIndex]) {
                sourcePoints.emplace_back(
                    static_cast<float>(point.x() * frameMat.cols),
                    static_cast<float>(point.y() * frameMat.rows));
            }

            cv::Mat sourceDebug = frameMat.clone();
            drawPointLabels(sourceDebug, sourcePoints);
            cv::imwrite(QDir(debugFolder).filePath(QStringLiteral("%1_undistorted_points.png").arg(roleFileStem(roleIndex))).toStdString(), sourceDebug);

            cv::Mat birdDebug = warped.clone();
            drawPointLabels(birdDebug, targetPoints);
            cv::imwrite(QDir(debugFolder).filePath(QStringLiteral("%1_bird_points.png").arg(roleFileStem(roleIndex))).toStdString(), birdDebug);

            debugStream << "Role " << roleNames[roleIndex] << "\n";
            debugStream << "Camera index: " << selectedCameraIndexForRole(roleIndex) << "\n";
            debugStream << "Camera description: " << selectedCameraDescriptionForRole(roleIndex) << "\n";
            debugStream << "Camera id: " << m_selectedCameraIds[roleIndex] << "\n";
            debugStream << "Fisheye model: " << m_undistorters[roleIndex].modelName() << "\n";
            debugStream << "Original image: " << roleFileStem(roleIndex) << "_orig.png " << sizeText(rawFrameMat) << "\n";
            debugStream << "Undistorted image: " << roleFileStem(roleIndex) << "_undistorted.png " << sizeText(frameMat) << "\n";
            debugStream << "Undistorted points image: " << roleFileStem(roleIndex) << "_undistorted_points.png\n";
            debugStream << "Bird image: " << roleFileStem(roleIndex) << "_bird.png " << sizeText(warped) << "\n";
            debugStream << "Bird points image: " << roleFileStem(roleIndex) << "_bird_points.png\n";
            debugStream << "Normalized source points:\n";
            for (int pointIndex = 0; pointIndex < m_points[roleIndex].size(); ++pointIndex) {
                const QPointF &point = m_points[roleIndex][pointIndex];
                debugStream << "  " << pointIndex + 1 << ": "
                            << QString::number(point.x(), 'g', 12) << ' '
                            << QString::number(point.y(), 'g', 12) << "\n";
            }
            debugStream << "Pixel source points:\n";
            for (int pointIndex = 0; pointIndex < m_points[roleIndex].size(); ++pointIndex) {
                const QPointF &point = m_points[roleIndex][pointIndex];
                debugStream << "  " << pointIndex + 1 << ": "
                            << QString::number(point.x() * frameMat.cols, 'g', 12) << ' '
                            << QString::number(point.y() * frameMat.rows, 'g', 12) << "\n";
            }
            debugStream << "Target points:\n";
            for (int pointIndex = 0; pointIndex < static_cast<int>(targetPoints.size()); ++pointIndex) {
                debugStream << "  " << pointIndex + 1 << ": "
                            << QString::number(targetPoints[pointIndex].x, 'g', 12) << ' '
                            << QString::number(targetPoints[pointIndex].y, 'g', 12) << "\n";
            }
            debugStream << "Homography:\n" << matrixText(homography) << "\n\n";
        }

        birdViews[roleIndex] = warped;
    }

    const cv::Mat stitched = view360::avm::AvmStitcher::stitch(birdViews);
    if (stitched.empty()) {
        m_stitchStatus = QStringLiteral("Could not build stitched view.");
        emit stitchedViewChanged();
        return {};
    }

    const QString path = stitchedSnapshotFilePath();
    QDir().mkpath(QFileInfo(path).absolutePath());
    if (!cv::imwrite(path.toStdString(), stitched)) {
        m_stitchStatus = QStringLiteral("Could not save stitched view.");
        emit stitchedViewChanged();
        return {};
    }

    if (m_debugOutputEnabled) {
        cv::imwrite(QDir(debugFolder).filePath(QStringLiteral("result.png")).toStdString(), stitched);
        if (debugStream.device()) {
            debugStream << "Result image: result.png " << sizeText(stitched) << "\n";
            debugStream.flush();
        }
    }

    m_stitchedImageUrl = QUrl::fromLocalFile(path).toString() + QStringLiteral("?v=%1").arg(QDateTime::currentMSecsSinceEpoch());
    m_stitchStatus = m_debugOutputEnabled
        ? QStringLiteral("Built stitched preview from fresh camera frames. Debug output: %1").arg(debugFolder)
        : QStringLiteral("Built stitched preview from fresh camera frames.");
    emit stitchedViewChanged();
    return m_stitchedImageUrl;
}

QVariantList AvmController::pointsForRole(int roleIndex) const
{
    QVariantList result;
    if (!validRoleIndex(roleIndex))
        return result;

    for (const QPointF &point : m_points[roleIndex])
        result.append(point);

    return result;
}

bool AvmController::addPoint(int roleIndex, double normalizedX, double normalizedY)
{
    if (!validRoleIndex(roleIndex) || m_points[roleIndex].size() >= requiredCalibrationPoints)
        return false;

    m_points[roleIndex].append(QPointF(qBound(0.0, normalizedX, 1.0), qBound(0.0, normalizedY, 1.0)));
    ++m_calibrationRevision;
    saveCalibration();
    emit calibrationChanged();
    return true;
}

void AvmController::undoPoint(int roleIndex)
{
    if (!validRoleIndex(roleIndex) || m_points[roleIndex].isEmpty())
        return;

    m_points[roleIndex].removeLast();
    ++m_calibrationRevision;
    saveCalibration();
    emit calibrationChanged();
}

void AvmController::clearPoints(int roleIndex)
{
    if (!validRoleIndex(roleIndex) || m_points[roleIndex].isEmpty())
        return;

    m_points[roleIndex].clear();
    ++m_calibrationRevision;
    saveCalibration();
    emit calibrationChanged();
}

void AvmController::saveCalibration()
{
    const QString path = calibrationFilePath();
    QDir().mkpath(QFileInfo(path).absolutePath());

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        m_snapshotStatus = QStringLiteral("Could not save calibration file: %1").arg(path);
        emit snapshotsChanged();
        return;
    }

    QTextStream stream(&file);
    stream << "View360Calibration 3\n";
    stream << "ImageSpace lens-undistorted\n";
    stream << "PointOrder left_square_bottom_left left_square_top_left left_square_bottom_right left_square_top_right right_square_bottom_left right_square_top_left right_square_bottom_right right_square_top_right\n";
    for (int roleIndex = 0; roleIndex < roleNames.size(); ++roleIndex) {
        stream << "Role " << roleNames[roleIndex] << "\n";
        stream << "CameraId " << m_selectedCameraIds[roleIndex] << "\n";
        stream << "Points " << m_points[roleIndex].size() << "\n";
        for (const QPointF &point : m_points[roleIndex])
            stream << QString::number(point.x(), 'g', 12) << ' ' << QString::number(point.y(), 'g', 12) << "\n";
        stream << "EndRole\n";
    }

    m_snapshotStatus = QStringLiteral("Saved calibration to %1").arg(path);
    emit snapshotsChanged();
}

void AvmController::loadCalibration()
{
    const QString path = calibrationFilePath();
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        m_snapshotStatus = QStringLiteral("No calibration file found yet: %1").arg(path);
        emit snapshotsChanged();
        ++m_calibrationRevision;
        emit calibrationChanged();
        return;
    }

    for (QVector<QPointF> &points : m_points)
        points.clear();

    QTextStream stream(&file);
    const QString header = stream.readLine().trimmed();
    if (header != QStringLiteral("View360Calibration 3")) {
        for (QVector<QPointF> &points : m_points)
            points.clear();
        m_snapshotStatus = QStringLiteral("Calibration file uses an old lens image space. Recalibrate after fisheye lens calibration: %1").arg(path);
        emit snapshotsChanged();
        ++m_calibrationRevision;
        emit calibrationChanged();
        return;
    }

    int currentRole = -1;
    int expectedPoints = 0;
    while (!stream.atEnd()) {
        const QString line = stream.readLine().trimmed();
        if (line.isEmpty() || line.startsWith(QLatin1Char('#')))
            continue;

        const QStringList parts = line.split(QLatin1Char(' '), Qt::SkipEmptyParts);
        if (parts.isEmpty())
            continue;

        if (parts[0] == QStringLiteral("Role") && parts.size() >= 2) {
            currentRole = roleNames.indexOf(parts[1]);
            expectedPoints = 0;
        } else if (parts[0] == QStringLiteral("CameraId") && currentRole >= 0) {
            m_selectedCameraIds[currentRole] = parts.mid(1).join(QLatin1Char(' '));
        } else if (parts[0] == QStringLiteral("Points") && parts.size() >= 2) {
            expectedPoints = parts[1].toInt();
        } else if (parts[0] == QStringLiteral("EndRole")) {
            currentRole = -1;
            expectedPoints = 0;
        } else if (currentRole >= 0 && expectedPoints > 0 && parts.size() >= 2 && m_points[currentRole].size() < requiredCalibrationPoints) {
            bool xOk = false;
            bool yOk = false;
            const double x = parts[0].toDouble(&xOk);
            const double y = parts[1].toDouble(&yOk);
            if (xOk && yOk)
                m_points[currentRole].append(QPointF(qBound(0.0, x, 1.0), qBound(0.0, y, 1.0)));
        }
    }

    saveAssignments();
    m_snapshotStatus = QStringLiteral("Loaded calibration from %1").arg(path);
    emit snapshotsChanged();
    emit assignmentsChanged();
    ++m_calibrationRevision;
    emit calibrationChanged();
}

void AvmController::resetCalibration()
{
    for (QVector<QPointF> &points : m_points)
        points.clear();

    ++m_calibrationRevision;
    saveCalibration();
    emit calibrationChanged();
}

bool AvmController::validRoleIndex(int roleIndex)
{
    return roleIndex >= 0 && roleIndex < roleNames.size();
}

QString AvmController::assignmentKey(int roleIndex)
{
    return QStringLiteral("%1CameraId").arg(roleNames[roleIndex].toLower());
}

void AvmController::refreshAvailableCameras()
{
    QStringList descriptions;
    const QList<QCameraDevice> cameras = m_mediaDevices.videoInputs();
    descriptions.reserve(cameras.size());
    for (const QCameraDevice &camera : cameras)
        descriptions.append(camera.description());

    if (descriptions == m_availableCameraDescriptions)
        return;

    m_availableCameraDescriptions = descriptions;
    emit camerasChanged();
    emit assignmentsChanged();
}

bool AvmController::ensureFeedForRole(int roleIndex)
{
    if (!validRoleIndex(roleIndex))
        return false;

    const int cameraIndex = selectedCameraIndexForRole(roleIndex);
    const QList<QCameraDevice> cameras = m_mediaDevices.videoInputs();
    if (cameraIndex < 0 || cameraIndex >= cameras.size())
        return false;

    if (!m_feeds[roleIndex])
        m_feeds[roleIndex] = std::make_unique<view360::avm::CameraFeed>(this);

    if (!m_feeds[roleIndex]->isReady())
        m_feeds[roleIndex]->setDevice(cameras[cameraIndex]);

    return true;
}

QString AvmController::snapshotFilePath(int roleIndex) const
{
    QString cacheRoot = QStandardPaths::writableLocation(QStandardPaths::CacheLocation);
    if (cacheRoot.isEmpty())
        cacheRoot = QDir::tempPath() + QStringLiteral("/View360");

    return QDir(cacheRoot).filePath(QStringLiteral("calibration_%1.png").arg(roleNames[roleIndex].toLower()));
}

QString AvmController::stitchedSnapshotFilePath() const
{
    QString cacheRoot = QStandardPaths::writableLocation(QStandardPaths::CacheLocation);
    if (cacheRoot.isEmpty())
        cacheRoot = QDir::tempPath() + QStringLiteral("/View360");

    return QDir(cacheRoot).filePath(QStringLiteral("stitched_snapshot.png"));
}

QString AvmController::debugInfoFolderPath() const
{
    return QDir(QDir::currentPath()).filePath(QStringLiteral("debugInfo"));
}

QString AvmController::lensSampleFilePath(int roleIndex) const
{
    QString cacheRoot = QStandardPaths::writableLocation(QStandardPaths::CacheLocation);
    if (cacheRoot.isEmpty())
        cacheRoot = QDir::tempPath() + QStringLiteral("/View360");

    return QDir(cacheRoot).filePath(QStringLiteral("fisheye_sample_%1.png").arg(roleNames[roleIndex].toLower()));
}

void AvmController::saveAssignments()
{
    QSettings settings;
    settings.beginGroup(QStringLiteral("cameraAssignments"));
    for (int roleIndex = 0; roleIndex < roleNames.size(); ++roleIndex)
        settings.setValue(assignmentKey(roleIndex), m_selectedCameraIds[roleIndex]);
    settings.endGroup();
    settings.sync();
}

void AvmController::loadAssignments()
{
    QSettings settings;
    settings.beginGroup(QStringLiteral("cameraAssignments"));
    for (int roleIndex = 0; roleIndex < roleNames.size(); ++roleIndex)
        m_selectedCameraIds[roleIndex] = settings.value(assignmentKey(roleIndex)).toString();
    settings.endGroup();
    emit assignmentsChanged();
}

void AvmController::saveFisheyeCalibration()
{
    const QString path = fisheyeCalibrationFilePath();
    QDir().mkpath(QFileInfo(path).absolutePath());

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
        return;

    QTextStream stream(&file);
    stream << "View360FisheyeCalibration 1\n";
    stream << "Checkerboard " << m_fisheyeCheckerboardColumns << ' ' << m_fisheyeCheckerboardRows << "\n";
    for (int roleIndex = 0; roleIndex < roleNames.size(); ++roleIndex) {
        stream << "Role " << roleNames[roleIndex] << "\n";
        stream << "Calibrated " << (m_fisheyeCalibrated[roleIndex] ? 1 : 0) << "\n";
        stream << "ImageSize " << m_fisheyeImageSizes[roleIndex].width << ' ' << m_fisheyeImageSizes[roleIndex].height << "\n";
        stream << "Samples " << m_fisheyeImagePoints[roleIndex].size() << "\n";
        stream << "Rms " << QString::number(m_fisheyeRms[roleIndex], 'g', 17) << "\n";
        if (m_fisheyeCalibrated[roleIndex] && !m_fisheyeCameraMatrices[roleIndex].empty() && !m_fisheyeDistortionCoefficients[roleIndex].empty()) {
            stream << "K " << matRowText(m_fisheyeCameraMatrices[roleIndex]) << "\n";
            stream << "D " << matRowText(m_fisheyeDistortionCoefficients[roleIndex]) << "\n";
        }
        stream << "EndRole\n";
    }
}

void AvmController::loadFisheyeCalibration()
{
    const QString path = fisheyeCalibrationFilePath();
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
        return;

    QTextStream stream(&file);
    const QString header = stream.readLine().trimmed();
    if (header != QStringLiteral("View360FisheyeCalibration 1"))
        return;

    int currentRole = -1;
    bool calibrated = false;
    cv::Size imageSize;
    double rms = 0.0;
    cv::Mat cameraMatrix;
    cv::Mat distortionCoefficients;

    auto finishRole = [&]() {
        if (currentRole < 0)
            return;

        if (calibrated && !imageSize.empty() && !cameraMatrix.empty() && !distortionCoefficients.empty()) {
            m_undistorters[currentRole].setCalibration(imageSize, cameraMatrix, distortionCoefficients);
            m_fisheyeCameraMatrices[currentRole] = cameraMatrix.clone();
            m_fisheyeDistortionCoefficients[currentRole] = distortionCoefficients.clone();
            m_fisheyeCalibrated[currentRole] = true;
            m_fisheyeImageSizes[currentRole] = imageSize;
            m_fisheyeRms[currentRole] = rms;
        }
    };

    while (!stream.atEnd()) {
        const QString line = stream.readLine().trimmed();
        if (line.isEmpty() || line.startsWith(QLatin1Char('#')))
            continue;

        const QStringList parts = line.split(QLatin1Char(' '), Qt::SkipEmptyParts);
        if (parts.isEmpty())
            continue;

        if (parts[0] == QStringLiteral("Checkerboard") && parts.size() >= 3) {
            m_fisheyeCheckerboardColumns = qBound(3, parts[1].toInt(), 30);
            m_fisheyeCheckerboardRows = qBound(3, parts[2].toInt(), 30);
        } else if (parts[0] == QStringLiteral("Role") && parts.size() >= 2) {
            finishRole();
            currentRole = roleNames.indexOf(parts[1]);
            calibrated = false;
            imageSize = {};
            rms = 0.0;
            cameraMatrix.release();
            distortionCoefficients.release();
        } else if (parts[0] == QStringLiteral("Calibrated") && parts.size() >= 2) {
            calibrated = parts[1].toInt() != 0;
        } else if (parts[0] == QStringLiteral("ImageSize") && parts.size() >= 3) {
            imageSize = cv::Size(parts[1].toInt(), parts[2].toInt());
        } else if (parts[0] == QStringLiteral("Rms") && parts.size() >= 2) {
            rms = parts[1].toDouble();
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
    emit fisheyeCalibrationChanged();
}