QT += core gui serialport

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

CONFIG += c++11

DEFINES += QT_DEPRECATED_WARNINGS

SOURCES += \
    main.cpp \
    mainwindow.cpp \
    modbusrtu.cpp \
    pcanmanager.cpp

# 添加数学库
LIBS += -lm

HEADERS += \
    mainwindow.h \
    modbusrtu.h \
    pcanmanager.h

RC_ICONS = Image/hand.ico

FORMS += \
    mainwindow.ui

# Windows 特定配置
win32 {
    INCLUDEPATH += $$PWD

    # 检查 PCAN 文件是否存在
    !exists($$PWD/PCANBasic.h) {
        error("PCANBasic.h not found at: $$PWD/PCANBasic.h")
    }
    !exists($$PWD/PCANBasic.lib) {
        error("PCANBasic.lib not found at: $$PWD/PCANBasic.lib")
    }
    !exists($$PWD/PCANBasic.dll) {
        warning("PCANBasic.dll not found - runtime may fail")
    }

    message("Using PCANBasic.lib from: $$PWD/PCANBasic.lib")
    LIBS += "$$PWD/PCANBasic.lib"
}

# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target

RESOURCES += \
    image.qrc

DISTFILES +=
