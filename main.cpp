#include "mainwindow.h"
#include <QApplication>

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);

    // 设置应用程序信息
    a.setApplicationName("PCAN Basic测试工具");
    a.setApplicationVersion("1.0");
    a.setOrganizationName("YourCompany");
    a.setWindowIcon(QIcon(":/Image/hand.ico"));  // 从资源文件

    MainWindow w;
    w.setWindowIcon(QIcon(":/Image/hand.ico"));  // 设置窗口图标
    w.show();

    return a.exec();
}
