#include "avm/AvmController.h"

#include <opencv2/core.hpp>

#include <QDebug>
#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlEngine>
#include <QUrl>

int main(int argc, char *argv[])
{
    QGuiApplication app(argc, argv);

    qDebug() << "OpenCV initialized:" << QString::fromStdString(cv::getVersionString());

    AvmController avmController;
    qmlRegisterSingletonInstance("View360", 1, 0, "AvmController", &avmController);

    QQmlApplicationEngine engine;
    engine.setInitialProperties({{QStringLiteral("avmController"), QVariant::fromValue(static_cast<QObject *>(&avmController))}});
    QObject::connect(
        &engine,
        &QQmlApplicationEngine::objectCreationFailed,
        &app,
        []() { QCoreApplication::exit(-1); },
        Qt::QueuedConnection);
    engine.load(QUrl(QStringLiteral("qrc:/qml/Main.qml")));

    return app.exec();
}