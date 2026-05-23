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

public:
    explicit LiveStitchController(QObject *parent = nullptr);
    ~LiveStitchController() override;

    bool running() const;
    QString status() const;
    double fps() const;
    QImage currentFrame() const;

    Q_INVOKABLE void start();
    Q_INVOKABLE void stop();

signals:
    void runningChanged();
    void statusChanged();
    void fpsChanged();
    void frameReady();

private:
    bool loadCalibration();
    bool loadFisheyeCalibration();
    bool setupFeeds();
    void renderNextFrame();
    void setStatus(const QString &status);
    void setRunning(bool running);
    void updateFps();

    QMediaDevices m_mediaDevices;
    QTimer m_renderTimer;
    std::array<std::unique_ptr<view360::avm::CameraFeed>, view360::avm::cameraRoleCount()> m_feeds;
    std::array<QString, view360::avm::cameraRoleCount()> m_cameraIds;
    std::array<view360::avm::CameraCalibration, view360::avm::cameraRoleCount()> m_calibrations;
    std::array<view360::avm::FisheyeUndistorter, view360::avm::cameraRoleCount()> m_undistorters;
    std::array<cv::Size, view360::avm::cameraRoleCount()> m_homographySizes;
    QImage m_currentFrame;
    QElapsedTimer m_fpsTimer;
    QString m_status;
    int m_framesSinceFpsUpdate = 0;
    double m_fps = 0.0;
    bool m_running = false;
    bool m_rendering = false;
};