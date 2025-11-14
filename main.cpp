#include "mainwindow.h"
#include <QApplication>

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);

    // 设置应用程序信息
    a.setApplicationName("PCAN Basic测试工具");
    a.setApplicationVersion("1.0");
    a.setOrganizationName("YourCompany");

    MainWindow w;
    w.show();

    return a.exec();
}
