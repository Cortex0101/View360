#include "LiveStitchController.h"
#include "LiveStitchFrameItem.h"

#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickStyle>

int main(int argc, char *argv[])
{
    QGuiApplication app(argc, argv);
    QGuiApplication::setApplicationName(QStringLiteral("View360 Live"));
    QQuickStyle::setStyle(QStringLiteral("Material"));

    qmlRegisterType<LiveStitchFrameItem>("View360.Live", 1, 0, "LiveStitchFrame");

    LiveStitchController controller;
    qmlRegisterSingletonInstance("View360.Live", 1, 0, "LiveStitch", &controller);
    QQmlApplicationEngine engine;
    engine.load(QUrl(QStringLiteral("qrc:/qml/LiveStitchMain.qml")));
    if (engine.rootObjects().isEmpty())
        return 1;

    return app.exec();
}