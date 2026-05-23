#include "avm/AvmController.h"

#include <opencv2/core.hpp>

#include <QDebug>
#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlEngine>
#include <QUrl>

// To build live.exe
// & "C:/Program Files/Microsoft Visual Studio/18/Community/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe" --build --preset qt-6.11-msvc2022-x64-debug --target appView360Live
// To run live.exe: $env:PATH = "C:\dev\SDK\OpenCV\opencv\build\x64\vc16\bin;C:\Qt\6.11.0\msvc2022_64\bin;" + $env:PATH; .\builds\Qt-6.11.0-msvc2022_64-x64\Debug\Debug\appView360Live.exe
// To run normal in debug: F5

/*
Latest:
To build relase:

Set-Location "C:\dev\projects\VSCode\360View\View360"

& "C:/Program Files/Microsoft Visual Studio/18/Community/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe" --preset qt-6.11-msvc2022-x64-debug -DVIEW360_ENABLE_PROFILE_DEBUG=OFF

& "C:/Program Files/Microsoft Visual Studio/18/Community/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe" --build "C:\dev\projects\VSCode\360View\View360\builds\Qt-6.11.0-msvc2022_64-x64\Debug" --config Release --target appView360Live

To run release:

$env:PATH = "C:\dev\SDK\OpenCV\opencv\build\x64\vc16\bin;C:\Qt\6.11.0\msvc2022_64\bin;" + $env:PATH
Set-Location "C:\dev\projects\VSCode\360View\View360"
.\builds\Qt-6.11.0-msvc2022_64-x64\Debug\Release\appView360Live.exe

*/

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