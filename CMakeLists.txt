cmake_minimum_required(VERSION 3.16)

project(View360 VERSION 0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTORCC ON)

option(VIEW360_ENABLE_PROFILE_DEBUG "Enable live pipeline profiling instrumentation" ON)

set(VIEW360_OPENCV_DIR "C:/dev/SDK/OpenCV/opencv/build/x64/vc16/lib")
if(NOT OpenCV_DIR AND EXISTS "${VIEW360_OPENCV_DIR}/OpenCVConfig.cmake")
    set(OpenCV_DIR "${VIEW360_OPENCV_DIR}" CACHE PATH "Path to the OpenCV package config" FORCE)
endif()

find_package(Qt6 6.11 REQUIRED COMPONENTS Core Quick QuickControls2 Multimedia)
find_package(OpenCV REQUIRED CONFIG)

qt_standard_project_setup(REQUIRES 6.11)

set(VIEW360_AVM_SOURCES
    src/avm/AvmStitcher.cpp
    src/avm/AvmStitcher.h
    src/avm/AvmTypes.h
    src/avm/CameraFeed.cpp
    src/avm/CameraFeed.h
    src/avm/FisheyeUndistorter.cpp
    src/avm/FisheyeUndistorter.h
    src/avm/ImageConversion.cpp
    src/avm/ImageConversion.h
)

qt_add_executable(appView360
    src/main.cpp
    src/avm/AvmController.cpp
    src/avm/AvmController.h
    ${VIEW360_AVM_SOURCES}
    ressources/qml.qrc
)

qt_add_executable(appView360Live
    src/live/main_live.cpp
    src/live/LiveStitchController.cpp
    src/live/LiveStitchController.h
    src/live/LiveStitchFrameItem.cpp
    src/live/LiveStitchFrameItem.h
    ${VIEW360_AVM_SOURCES}
    ressources/live_qml.qrc
)

set_target_properties(appView360 PROPERTIES
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
    MACOSX_BUNDLE TRUE
    WIN32_EXECUTABLE TRUE
)

set_target_properties(appView360Live PROPERTIES
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
    MACOSX_BUNDLE TRUE
    WIN32_EXECUTABLE TRUE
)

target_link_libraries(appView360
    PRIVATE
        Qt6::Core
        Qt6::Quick
        Qt6::QuickControls2
        Qt6::Multimedia
        ${OpenCV_LIBS}
)

target_link_libraries(appView360Live
    PRIVATE
        Qt6::Core
        Qt6::Quick
        Qt6::QuickControls2
        Qt6::Multimedia
        ${OpenCV_LIBS}
)

target_include_directories(appView360 PRIVATE ${OpenCV_INCLUDE_DIRS})
target_include_directories(appView360Live PRIVATE ${OpenCV_INCLUDE_DIRS})

if(VIEW360_ENABLE_PROFILE_DEBUG)
    target_compile_definitions(appView360Live PRIVATE ENABLE_PROFILE_DEBUG)
endif()

if(MSVC)
    target_compile_options(appView360 PRIVATE /FI${CMAKE_CURRENT_SOURCE_DIR}/src/msvc_qt65_compat.h)
    target_compile_options(appView360Live PRIVATE /FI${CMAKE_CURRENT_SOURCE_DIR}/src/msvc_qt65_compat.h)
endif()

include(GNUInstallDirs)
install(TARGETS appView360
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(TARGETS appView360Live
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
