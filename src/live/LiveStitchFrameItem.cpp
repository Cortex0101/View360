#include "LiveStitchFrameItem.h"

#include "LiveStitchController.h"

#include <QPainter>

LiveStitchFrameItem::LiveStitchFrameItem(QQuickItem *parent)
    : QQuickPaintedItem(parent)
{
    setAntialiasing(false);
    setRenderTarget(QQuickPaintedItem::FramebufferObject);
}

LiveStitchController *LiveStitchFrameItem::controller() const
{
    return m_controller;
}

void LiveStitchFrameItem::setController(LiveStitchController *controller)
{
    if (m_controller == controller)
        return;

    if (m_frameConnection)
        disconnect(m_frameConnection);

    m_controller = controller;
    if (m_controller)
        m_frameConnection = connect(m_controller, &LiveStitchController::frameReady, this, [this]() { update(); });

    emit controllerChanged();
    update();
}

void LiveStitchFrameItem::paint(QPainter *painter)
{
    painter->fillRect(boundingRect(), QColor(11, 18, 32));
    if (!m_controller)
        return;

    const QImage frame = m_controller->currentFrame();
    if (frame.isNull())
        return;

    const QSizeF scaled = frame.size().scaled(boundingRect().size().toSize(), Qt::KeepAspectRatio);
    const QRectF target(
        (width() - scaled.width()) * 0.5,
        (height() - scaled.height()) * 0.5,
        scaled.width(),
        scaled.height());
    painter->drawImage(target, frame);
}