#pragma once

#include "AvmTypes.h"
#include "FisheyeUndistorter.h"

#include <QMediaDevices>
#include <QObject>
#include <QPointF>
#include <QStringList>
#include <QVariantList>

#include <array>
#include <memory>
#include <vector>

namespace view360::avm {
class CameraFeed;
}

class AvmController : public QObject
{
    Q_OBJECT
    Q_PROPERTY(QStringList cameraRoles READ cameraRoles CONSTANT)
    Q_PROPERTY(QStringList availableCameraDescriptions READ availableCameraDescriptions NOTIFY camerasChanged)
    Q_PROPERTY(bool calibrationComplete READ calibrationComplete NOTIFY calibrationChanged)
    Q_PROPERTY(int calibrationRevision READ calibrationRevision NOTIFY calibrationChanged)
    Q_PROPERTY(QString calibrationSummary READ calibrationSummary NOTIFY calibrationChanged)
    Q_PROPERTY(QString deviceAssignmentSummary READ deviceAssignmentSummary NOTIFY assignmentsChanged)
    Q_PROPERTY(QString snapshotStatus READ snapshotStatus NOTIFY snapshotsChanged)
    Q_PROPERTY(QString stitchedImageUrl READ stitchedImageUrl NOTIFY stitchedViewChanged)
    Q_PROPERTY(QString stitchStatus READ stitchStatus NOTIFY stitchedViewChanged)
    Q_PROPERTY(QString calibrationFilePath READ calibrationFilePath CONSTANT)
    Q_PROPERTY(QString fisheyeCalibrationFilePath READ fisheyeCalibrationFilePath CONSTANT)
    Q_PROPERTY(QString fisheyeCalibrationSummary READ fisheyeCalibrationSummary NOTIFY fisheyeCalibrationChanged)
    Q_PROPERTY(int fisheyeCheckerboardColumns READ fisheyeCheckerboardColumns WRITE setFisheyeCheckerboardColumns NOTIFY fisheyeCalibrationChanged)
    Q_PROPERTY(int fisheyeCheckerboardRows READ fisheyeCheckerboardRows WRITE setFisheyeCheckerboardRows NOTIFY fisheyeCalibrationChanged)
    Q_PROPERTY(bool debugOutputEnabled READ debugOutputEnabled WRITE setDebugOutputEnabled NOTIFY debugOutputChanged)
    Q_PROPERTY(QString debugInfoFolder READ debugInfoFolder CONSTANT)

public:
    explicit AvmController(QObject *parent = nullptr);
    ~AvmController() override;

    QStringList cameraRoles() const;
    QStringList availableCameraDescriptions() const;
    bool calibrationComplete() const;
    int calibrationRevision() const;
    QString calibrationSummary() const;
    QString deviceAssignmentSummary() const;
    QString snapshotStatus() const;
    QString stitchedImageUrl() const;
    QString stitchStatus() const;
    QString calibrationFilePath() const;
    QString fisheyeCalibrationFilePath() const;
    QString fisheyeCalibrationSummary() const;
    int fisheyeCheckerboardColumns() const;
    void setFisheyeCheckerboardColumns(int columns);
    int fisheyeCheckerboardRows() const;
    void setFisheyeCheckerboardRows(int rows);
    bool debugOutputEnabled() const;
    void setDebugOutputEnabled(bool enabled);
    QString debugInfoFolder() const;

    Q_INVOKABLE int requiredPointCount() const;
    Q_INVOKABLE QString roleName(int roleIndex) const;
    Q_INVOKABLE int pointCount(int roleIndex) const;
    Q_INVOKABLE bool roleCalibrated(int roleIndex) const;
    Q_INVOKABLE int selectedCameraIndexForRole(int roleIndex) const;
    Q_INVOKABLE void setSelectedCameraIndexForRole(int roleIndex, int cameraIndex);
    Q_INVOKABLE QString selectedCameraDescriptionForRole(int roleIndex) const;
    Q_INVOKABLE bool startCameraForRole(int roleIndex);
    Q_INVOKABLE void stopCameraForRole(int roleIndex);
    Q_INVOKABLE int requiredFisheyeCalibrationSamples() const;
    Q_INVOKABLE int fisheyeCalibrationSampleCount(int roleIndex) const;
    Q_INVOKABLE bool fisheyeCalibrated(int roleIndex) const;
    Q_INVOKABLE QString captureFisheyeCalibrationSample(int roleIndex);
    Q_INVOKABLE void calibrateFisheyeForRole(int roleIndex);
    Q_INVOKABLE void clearFisheyeCalibrationSamples(int roleIndex);
    Q_INVOKABLE void resetFisheyeCalibration(int roleIndex);
    Q_INVOKABLE QString captureCalibrationSnapshot(int roleIndex);
    Q_INVOKABLE QString snapshotUrlForRole(int roleIndex) const;
    Q_INVOKABLE QString buildStitchedSnapshotView();
    Q_INVOKABLE QVariantList pointsForRole(int roleIndex) const;
    Q_INVOKABLE bool addPoint(int roleIndex, double normalizedX, double normalizedY);
    Q_INVOKABLE void undoPoint(int roleIndex);
    Q_INVOKABLE void clearPoints(int roleIndex);
    Q_INVOKABLE void saveCalibration();
    Q_INVOKABLE void loadCalibration();
    Q_INVOKABLE void resetCalibration();

signals:
    void camerasChanged();
    void assignmentsChanged();
    void snapshotsChanged();
    void stitchedViewChanged();
    void calibrationChanged();
    void fisheyeCalibrationChanged();
    void debugOutputChanged();

private:
    static bool validRoleIndex(int roleIndex);
    static QString assignmentKey(int roleIndex);

    void refreshAvailableCameras();
    bool ensureFeedForRole(int roleIndex);
    QString snapshotFilePath(int roleIndex) const;
    QString stitchedSnapshotFilePath() const;
    QString debugInfoFolderPath() const;
    QString lensSampleFilePath(int roleIndex) const;
    void saveAssignments();
    void loadAssignments();
    void saveFisheyeCalibration();
    void loadFisheyeCalibration();

    QMediaDevices m_mediaDevices;
    std::array<QVector<QPointF>, view360::avm::cameraRoleCount()> m_points;
    std::array<std::vector<std::vector<cv::Point2f>>, view360::avm::cameraRoleCount()> m_fisheyeImagePoints;
    std::array<cv::Size, view360::avm::cameraRoleCount()> m_fisheyeImageSizes;
    std::array<cv::Mat, view360::avm::cameraRoleCount()> m_fisheyeCameraMatrices;
    std::array<cv::Mat, view360::avm::cameraRoleCount()> m_fisheyeDistortionCoefficients;
    std::array<bool, view360::avm::cameraRoleCount()> m_fisheyeCalibrated = {};
    std::array<double, view360::avm::cameraRoleCount()> m_fisheyeRms = {};
    std::array<QString, view360::avm::cameraRoleCount()> m_selectedCameraIds;
    std::array<std::unique_ptr<view360::avm::CameraFeed>, view360::avm::cameraRoleCount()> m_feeds;
    std::array<view360::avm::FisheyeUndistorter, view360::avm::cameraRoleCount()> m_undistorters;
    std::array<QString, view360::avm::cameraRoleCount()> m_snapshotUrls;
    QStringList m_availableCameraDescriptions;
    QString m_snapshotStatus;
    QString m_stitchedImageUrl;
    QString m_stitchStatus;
    int m_calibrationRevision = 0;
    int m_fisheyeCheckerboardColumns = 9;
    int m_fisheyeCheckerboardRows = 6;
    bool m_debugOutputEnabled = false;
};