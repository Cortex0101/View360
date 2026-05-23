#include "CameraFeed.h"

#include <QCameraDevice>
#include <QCameraFormat>
#include <QEventLoop>
#include <QTimer>
#include <QVideoFrame>

namespace {

QCameraFormat preferredCameraFormat(const QCameraDevice &device)
{
    const QList<QCameraFormat> formats = device.videoFormats();
    if (formats.isEmpty())
        return {};

    constexpr int preferredPixelCount = 640 * 480;
    QCameraFormat smallestFormat = formats.front();
    QCameraFormat preferredFormat;
    int preferredArea = 0;

    for (const QCameraFormat &format : formats) {
        const QSize resolution = format.resolution();
        const int area = resolution.width() * resolution.height();
        const QSize smallestResolution = smallestFormat.resolution();
        const int smallestArea = smallestResolution.width() * smallestResolution.height();

        if (area < smallestArea)
            smallestFormat = format;

        if (area <= preferredPixelCount && area >= preferredArea) {
            preferredFormat = format;
            preferredArea = area;
        }
    }

    return preferredFormat.isNull() ? smallestFormat : preferredFormat;
}

} // namespace

namespace view360::avm {

CameraFeed::CameraFeed(QObject *parent)
    : QObject(parent)
{
    m_captureSession.setVideoSink(&m_videoSink);
    connect(&m_videoSink, &QVideoSink::videoFrameChanged, this, [this](const QVideoFrame &frame) {
        QImage image = frame.toImage();
        if (!image.isNull())
            m_latestFrame = image.copy();
    });
}

CameraFeed::~CameraFeed()
{
    stop();
}

void CameraFeed::setDevice(const QCameraDevice &device)
{
    stop();
    m_camera = std::make_unique<QCamera>(device);
    const QCameraFormat format = preferredCameraFormat(device);
    if (!format.isNull())
        m_camera->setCameraFormat(format);
    m_captureSession.setCamera(m_camera.get());
    m_latestFrame = {};
}

void CameraFeed::clearDevice()
{
    stop();
    m_captureSession.setCamera(nullptr);
    m_camera.reset();
    m_latestFrame = {};
}

void CameraFeed::start()
{
    if (m_camera)
        m_camera->start();
}

void CameraFeed::stop()
{
    if (m_camera)
        m_camera->stop();
}

bool CameraFeed::isReady() const
{
    return m_camera != nullptr;
}

QImage CameraFeed::captureFrame(int timeoutMs)
{
    if (!m_camera)
        return {};

    QImage capturedFrame;
    QEventLoop eventLoop;
    QTimer timeoutTimer;
    timeoutTimer.setSingleShot(true);

    const QMetaObject::Connection frameConnection = connect(&m_videoSink, &QVideoSink::videoFrameChanged, this,
        [&capturedFrame, &eventLoop](const QVideoFrame &frame) {
            const QImage image = frame.toImage();
            if (!image.isNull()) {
                capturedFrame = image.copy();
                eventLoop.quit();
            }
        });
    const QMetaObject::Connection timeoutConnection = connect(&timeoutTimer, &QTimer::timeout, &eventLoop, &QEventLoop::quit);

    m_camera->start();
    timeoutTimer.start(timeoutMs);
    eventLoop.exec();

    disconnect(frameConnection);
    disconnect(timeoutConnection);

    return capturedFrame.isNull() ? m_latestFrame : capturedFrame;
}

QImage CameraFeed::latestFrameImage() const
{
    return m_latestFrame;
}

} // namespace view360::avm