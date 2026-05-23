#pragma once

#include <QCamera>
#include <QImage>
#include <QMediaCaptureSession>
#include <QObject>
#include <QVideoSink>

#include <memory>

class QCameraDevice;

namespace view360::avm {

class CameraFeed : public QObject
{
    Q_OBJECT

public:
    explicit CameraFeed(QObject *parent = nullptr);
    ~CameraFeed() override;

    void setDevice(const QCameraDevice &device);
    void clearDevice();
    void start();
    void stop();
    bool isReady() const;
    QImage captureFrame(int timeoutMs = 1500);
    QImage latestFrameImage() const;

private:
    std::unique_ptr<QCamera> m_camera;
    QMediaCaptureSession m_captureSession;
    QVideoSink m_videoSink;
    QImage m_latestFrame;
};

} // namespace view360::avm