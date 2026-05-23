#pragma once

#include <QPointer>
#include <QQuickPaintedItem>

class LiveStitchController;

class LiveStitchFrameItem : public QQuickPaintedItem
{
    Q_OBJECT
    Q_PROPERTY(LiveStitchController *controller READ controller WRITE setController NOTIFY controllerChanged)

public:
    explicit LiveStitchFrameItem(QQuickItem *parent = nullptr);

    LiveStitchController *controller() const;
    void setController(LiveStitchController *controller);
    void paint(QPainter *painter) override;

signals:
    void controllerChanged();

private:
    QPointer<LiveStitchController> m_controller;
    QMetaObject::Connection m_frameConnection;
};