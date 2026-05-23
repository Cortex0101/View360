#pragma once

#include "../avm/AvmTypes.h"
#include "../avm/FisheyeUndistorter.h"

#include <opencv2/core.hpp>

#include <QElapsedTimer>
#include <QImage>
#include <QMediaDevices>
#include <QObject>
#include <QString>
#include <QTimer>

#include <array>
#include <memory>

namespace view360::avm {
class CameraFeed;
}

class LiveStitchController : public QObject
{
    Q_OBJECT
    Q_PROPERTY(bool running READ running NOTIFY runningChanged)
    Q_PROPERTY(QString status READ status NOTIFY statusChanged)
    Q_PROPERTY(double fps READ fps NOTIFY fpsChanged)
    Q_PROPERTY(QString profileSummary READ profileSummary NOTIFY profileSummaryChanged)

public:
    explicit LiveStitchController(QObject *parent = nullptr);
    ~LiveStitchController() override;

    bool running() const;
    QString status() const;
    double fps() const;
    QString profileSummary() const;
    QImage currentFrame() const;

    Q_INVOKABLE void start();
    Q_INVOKABLE void stop();

signals:
    void runningChanged();
    void statusChanged();
    void fpsChanged();
    void profileSummaryChanged();
    void frameReady();

private:
    bool loadCalibration();
    bool loadFisheyeCalibration();
    bool setupFeeds();
    void renderNextFrame();
    void setStatus(const QString &status);
    void setRunning(bool running);
    void updateFps();

    struct LiveWarpCache {
        cv::Size inputSize;
        cv::Rect bounds;
        cv::Mat homography;
        cv::Mat fusedMapX;
        cv::Mat fusedMapY;
    };

#ifdef ENABLE_PROFILE_DEBUG
    struct ProfileFrameTimes {
        double grabMs = 0.0;
        double convertMs = 0.0;
        double undistortMs = 0.0;
        double homographyMs = 0.0;
        double warpMs = 0.0;
        double cameraWallMs = 0.0;
        double stitchMs = 0.0;
        double qImageMs = 0.0;
        double totalMs = 0.0;
    };

    void recordProfileFrame(const ProfileFrameTimes &times);
#endif

    QMediaDevices m_mediaDevices;
    QTimer m_renderTimer;
    std::array<std::unique_ptr<view360::avm::CameraFeed>, view360::avm::cameraRoleCount()> m_feeds;
    std::array<QString, view360::avm::cameraRoleCount()> m_cameraIds;
    std::array<view360::avm::CameraCalibration, view360::avm::cameraRoleCount()> m_calibrations;
    std::array<view360::avm::FisheyeUndistorter, view360::avm::cameraRoleCount()> m_undistorters;
    std::array<cv::Size, view360::avm::cameraRoleCount()> m_homographySizes;
    std::array<LiveWarpCache, view360::avm::cameraRoleCount()> m_liveWarpCaches;
    QImage m_currentFrame;
    QElapsedTimer m_fpsTimer;
    QString m_status;
    QString m_profileSummary;
    int m_framesSinceFpsUpdate = 0;
    double m_fps = 0.0;
    bool m_running = false;
    bool m_rendering = false;

#ifdef ENABLE_PROFILE_DEBUG
    ProfileFrameTimes m_profileTotals;
    int m_profileFrameCount = 0;
#endif
};