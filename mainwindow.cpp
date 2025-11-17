#include "mainwindow.h"
#include "ui_mainwindow.h"
#include <QDateTime>
#include <QElapsedTimer>
#include <QMessageBox>
#include <QScrollBar>
#include <QThread>
#include <QtMath>
#include "modbusrtu.h"

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , m_pcanManager(new PCANManager(this))
    ,m_modbus(new ModbusRTU(this))
    , m_searchTimer(new QTimer(this))
    ,m_sendTimer(new QTimer(this))  // 新增
    ,m_sendInterval(70)          // 默认70ms
    ,m_sendCount(0)                  // 发送计数
{
    ui->setupUi(this);

    // 设置窗口标题
    setWindowTitle("PCAN Basic通信测试工具");
    setFixedSize(870, 640);
    // 初始化UI状态
    updateButtonStates();
    update485ButtonStates();
    setupInitialValues();

    // 设置文本框只读
    ui->textMessages->setReadOnly(true);

    // 设置默认值
    ui->editCanId->setText("01");
    ui->editCanData->setText("a1 00 0f e8 03");

    // 连接信号槽
    setupConnections();

    //初始化变量
    variabelInit();

    // 设置查找定时器
    m_searchTimer->setSingleShot(false);
    connect(m_searchTimer, &QTimer::timeout, this, &MainWindow::sendNextSearchFrame);
    // 设置获取压力传感器数据定时器
    m_sendTimer->setInterval(m_sendInterval);
    connect(m_sendTimer, &QTimer::timeout, this, &MainWindow::sendTimerData);

    // 在启动时显示欢迎信息
    ui->textMessages->append(QString("[%1] 欢迎使用PCAN Basic通信测试工具")
                            .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
    ui->textMessages->append(QString("[%1] 请先点击\"初始化PCAN\"按钮")
                            .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));


    // 初始扫描串口
    refreshSerialPorts();
}

MainWindow::~MainWindow()
{
    delete ui;
}

void MainWindow::updateCounters()
{
    // 简单版本：在状态栏显示计数
    statusBar()->showMessage(QString("发送: %1 接收: %2").arg(m_txCount).arg(m_rxCount), 2000);

    //qDebug() << "计数器更新 - 发送:" << m_txCount << "接收:" << m_rxCount;
}

void MainWindow::setupConnections()
{
    connect(m_pcanManager, &PCANManager::messageReceived, this, &MainWindow::onMessageReceived);
    connect(m_pcanManager, &PCANManager::errorOccurred, this, &MainWindow::onErrorOccurred);
    connect(m_pcanManager, &PCANManager::statusChanged, this, &MainWindow::onStatusChanged);

    // 连接Modbus信号
    connect(m_modbus, &ModbusRTU::responseReceived, this, &MainWindow::onResponseReceived_RTU);
    connect(m_modbus, &ModbusRTU::errorOccurred, this, &MainWindow::onErrorOccurred_RTU);
    connect(m_modbus, &ModbusRTU::connectionStatusChanged, this, &MainWindow::onConnectionStatusChanged_RTU);

}


void MainWindow::updateButtonStates()
{
    bool initialized = m_pcanManager->isInitialized();

    //ui->btnSend->setEnabled(initialized);
    //ui->groupControl->setEnabled(initialized);
    ui->groupSend->setEnabled(initialized);
    ui->groupBox_2->setEnabled(initialized);
    ui->groupBox->setEnabled(initialized);
    ui->groupReceive->setEnabled(initialized);
    ui->groupBox_10->setEnabled(initialized);
    ui->groupBox_9->setEnabled(initialized);

    ui->btnInitialize->setEnabled(!initialized);
    ui->btnUninitialize->setEnabled(initialized);
    ui->motorIdLineEdit->setEnabled(initialized);
    ui->label_3->setEnabled(initialized);
    ui->SearchButton->setEnabled(initialized);
    ui->btnClearFault->setEnabled(initialized);
    ui->repotFeelingrbtn->setEnabled(initialized);
    ui->stopRepotFeelingrbtn->setEnabled(initialized);

    ui->motorIdLineEdit->clear();
}

void MainWindow::update485ButtonStates()
{
     bool initialized =m_modbus->isConnected();
     ui->groupBox_4->setEnabled(initialized);
     ui->groupBox_8->setEnabled(initialized);
     ui->zeroCalibrationbtn->setEnabled(initialized);
     ui->btnGetBSQJNData->setEnabled(initialized);
}

void MainWindow::variabelInit()
{

}

void MainWindow::updataFeelingEdit(quint32 id,uint32_t F)
{
    switch (id)
    {
    case 1:
        ui->ID1FEdit->setText(QString::number(F));
    break;
    case 2:
        //ui->ID1FEdit->setText(QString::number(F));
    break;
    case 3:
        ui->ID2FEdit->setText(QString::number(F));
    break;
    case 4:
        ui->ID3FEdit->setText(QString::number(F));
    break;
    case 5:
        ui->ID4FEdit->setText(QString::number(F));
    break;
    case 6:
        ui->ID5FEdit->setText(QString::number(F));
    break;
    }

}

void MainWindow::parseMFingerInfo(quint32 id,const QByteArray &data)
{
    if (data.size() < 2|| id > 6) {
        // 数据长度不足，无法解析
        return;
    }
    quint32 travelValue = 0;
    // 解析 CMD 字段
    handInfo[id].cmd = (data[0] >> 0) & 0xFF;

    // 根据 CMD 的值解析其他字段
    switch (handInfo[id].cmd) {
        case 0xEE:
        case 0xA0:
        case 0xAA: // 示例 CMD 值，你可以根据实际需求修改
        // 解析 status 字段
           handInfo[id].status = (data[1]) & 0xFF;
           // 解析 P 字段 (12 bits)
           handInfo[id].P = (data[2] & 0xFF) | ((data[3] & 0x0F) << 8);
           // 解析 V 字段 (12 bits)
           handInfo[id].V = ((data[3] >> 4) & 0x0F) | ((data[4] & 0xFF) << 4);
           // 解析 l 字段 (12 bits)
           handInfo[id].l = (data[5] & 0xFF) | ((data[6] & 0x0F) << 8);
           // 解析 F 字段 (12 bits)
           handInfo[id].F = ((data[6] >> 4) & 0x0F) | ((data[7] & 0xFF) << 4);
           if(ui->checkBox_ant->isChecked())
           {
                travel_ant[id].P_real = handInfo[id].P;
           }
           else
           {
                travel[id].P_real = handInfo[id].P;
           }
           if(handInfo[id].cmd == 0xEE)
           {
                updataFeelingEdit(id+1,handInfo[id].F);
           }
           qDebug()<<"status"<<handInfo[id].status<<"P"<<handInfo[id].P<<"V"<<handInfo[id].V<<"l"<<handInfo[id].l<<"F"<<handInfo[id].F;
        break;
        case 0xAB:
        travelValue = static_cast<quint8>(data.at(1)) |
                             (static_cast<quint8>(data.at(2)) << 8) |
                             (static_cast<quint8>(data.at(3)) << 16) |
                             (static_cast<quint8>(data.at(4)) << 24);
        if(ui->checkBox_ant->isChecked())
        {
            travel_ant[id].S_real = travelValue;
            qDebug()<<travel_ant[id].S_real<<"   "<<travelValue;
        }
        else
        {
            travel[id].S_real = travelValue;
            qDebug()<<travel[id].S_real<<"   "<<travelValue;
        }
        break;
        case 0xAE:
        travelValue = static_cast<quint8>(data.at(1)) |
                             (static_cast<quint8>(data.at(2)) << 8) |
                             (static_cast<quint8>(data.at(3)) << 16) |
                             (static_cast<quint8>(data.at(4)) << 24);
        if(ui->checkBox_ant->isChecked())
        {
            travel_ant[id].H_real = travelValue;
            qDebug()<<travel_ant[id].H_real<<"   "<<travelValue;
        }
        else
        {
            travel[id].H_real = travelValue;
            qDebug()<<travel[id].H_real<<"   "<<travelValue;
        }
        break;
        case 0xB0:
        travelValue = static_cast<quint8>(data.at(1)) |
                             (static_cast<quint8>(data.at(2)) << 8) |
                             (static_cast<quint8>(data.at(3)) << 16) |
                             (static_cast<quint8>(data.at(4)) << 24);
        if(ui->checkBox_ant->isChecked())
        {
            travel_ant[id].L_real = travelValue;
        }
        else
        {
            travel[id].L_real = travelValue;
        }
        qDebug()<<travel[id].L_real<<"   "<<travelValue;
    break;
        default:
            // 未知 CMD 值，无法解析
            break;
    }
}

void MainWindow::on_btnInitialize_clicked()
{
    if (m_pcanManager->initialize(PCAN_BAUD_1M)) {
        // 初始化成功
        updateButtonStates();
        m_pcanManager->startReceiving();
    } else {
        // 初始化失败
        QString message = QString("[%1] ✗ PCAN初始化失败")
                         .arg(QDateTime::currentDateTime().toString("hh:mm:ss"));
        ui->textMessages->append(message);
        ui->textMessages->append(QString("[%1] 可能的原因：")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
        ui->textMessages->append(QString("[%1] 1. PCAN设备未连接到USB端口")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
        ui->textMessages->append(QString("[%1] 2. 设备被其他程序占用")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
    }

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void MainWindow::on_btnUninitialize_clicked()
{
    // 然后关闭PCAN
    m_pcanManager->uninitialize();
    updateButtonStates();

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void MainWindow::on_btnSend_clicked()
{
    // 验证CAN ID
    bool ok;
    quint32 id = ui->editCanId->text().toUInt(&ok, 16);
    if (!ok || id > 0x7FF) {
        QMessageBox::warning(this, "输入错误", "CAN ID必须是0-0x7FF之间的16进制数");
        ui->editCanId->setFocus();
        return;
    }

    // 验证数据
    QString dataStr = ui->editCanData->text().replace(" ", "");
    if (dataStr.length() % 2 != 0) {
        QMessageBox::warning(this, "输入错误", "数据长度必须是偶数个16进制字符");
        ui->editCanData->setFocus();
        return;
    }

    QByteArray data = QByteArray::fromHex(dataStr.toLatin1());
    if (data.size() > 8) {
        QMessageBox::warning(this, "输入错误", "数据不能超过8字节");
        ui->editCanData->setFocus();
        return;
    }

    // 发送消息
    if (m_pcanManager->sendMessage(id, data)) {
        QString message = QString("[%1] 发送 → ID: 0x%2, 数据: %3")
                         .arg(QDateTime::currentDateTime().toString("hh:mm:ss.zzz"))
                         .arg(id, 3, 16, QLatin1Char('0'))
                         .arg(dataStr.toUpper());
        ui->textMessages->append(message);

        // 自动滚动到底部
        QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
        scrollbar->setValue(scrollbar->maximum());
    }
}

void MainWindow::on_btnClearMessages_clicked()
{
    ui->textMessages->clear();

    // 清空后重新显示当前状态
    if (m_pcanManager->isInitialized()) {
        ui->textMessages->append(QString("[%1] 设备已初始化，正在接收消息")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
    } else {
        ui->textMessages->append(QString("[%1] 设备未初始化，请点击\"初始化PCAN\"")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
    }
}
/*
void MainWindow::onMessageReceived(quint32 id, const QByteArray &data, quint64 timestamp)
{
    QString dataHex;
        for (int i = 0; i < data.size(); i++) {
            dataHex += QString("%1 ").arg(static_cast<quint8>(data.at(i)), 2, 16, QLatin1Char('0'));
        }
        //logMessage(QString("Received: ID=%1, Data=%2").arg(id, 0, 16).arg(dataHex.trimmed()));

        // 解析行程值（假设数据格式为 0xAB + 行程值（小端模式，四字节））
        if (data.size() >= 5 && static_cast<quint8>(data.at(0)) == 0xAB) {
            quint32 travelValue = static_cast<quint8>(data.at(1)) |
                                 (static_cast<quint8>(data.at(2)) << 8) |
                                 (static_cast<quint8>(data.at(3)) << 16) |
                                 (static_cast<quint8>(data.at(4)) << 24);
            m_currentTravel = travelValue;
            //updateTravelLineEdit();
            //logMessage(QString("Updated travel value: %1").arg(m_currentTravel));
            qDebug()<<m_currentTravel;
        }

        // 检查数据是否包含 0x69 0x48 0x61 0x6E
        if (data.size() >= 4) {
            bool match = false;
            for (int i = 0; i <= data.size() - 4; i++) {
                if (static_cast<quint8>(data.at(i)) == 0x69 &&
                    static_cast<quint8>(data.at(i + 1)) == 0x48 &&
                    static_cast<quint8>(data.at(i + 2)) == 0x61 &&
                    static_cast<quint8>(data.at(i + 3)) == 0x6E) {
                    match = true;
                    break;
                }
            }

            if (match) {
                quint32 convertedId = id - 0x100; // 将 0x101 转换为 1，0x102 转换为 2，依此类推
                QString idStr = QString::number(convertedId); // 将 ID 转换为整数字符串

                // 检查是否已经存在该 ID，避免重复添加
                if (ui->motorIdLineEdit->findText(idStr) == -1) {
                    ui->motorIdLineEdit->addItem(idStr); // 添加到下拉框
                }
            }
    }
    QString message = QString("[%1] 接收 ← ID: 0x%2, 数据: %3, 长度: %4字节")
                     .arg(QDateTime::fromMSecsSinceEpoch(timestamp / 1000).toString("hh:mm:ss.zzz"))
                     .arg(id, 3, 16, QLatin1Char('0'))
                     .arg(QString(data.toHex().toUpper()))
                     .arg(data.size());

    ui->textMessages->append(message);

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}*/
void MainWindow::onMessageReceived(quint32 id, const QByteArray &data, quint64 timestamp)
{

    // 检查数据是否包含 0x69 0x48 0x61 0x6E
    if (data.size() >= 4) {
        bool match = false;
        for (int i = 0; i <= data.size() - 4; i++) {
            if (static_cast<quint8>(data.at(i)) == 0x69 &&
                static_cast<quint8>(data.at(i + 1)) == 0x48 &&
                static_cast<quint8>(data.at(i + 2)) == 0x61 &&
                static_cast<quint8>(data.at(i + 3)) == 0x6E) {
                match = true;
                break;
            }
        }
        if (match) {
            quint32 convertedId = id - 0x100; // 将 0x101 转换为 1，0x102 转换为 2，依此类推
            QString idStr = QString::number(convertedId); // 将 ID 转换为整数字符串
            // 检查是否已经存在该 ID，避免重复添加
            if (ui->motorIdLineEdit->findText(idStr) == -1) {
                ui->motorIdLineEdit->addItem(idStr); // 添加到下拉框
            }
        }
    }
    quint32 InfoId = id - 0x101;
    // 解析数据
    parseMFingerInfo(InfoId,data);

    // 构建日志消息
    QString message = QString("[%1] 接收 ← ID: 0x%2, 数据: %3, 长度: %4字节")
                      .arg(QDateTime::fromMSecsSinceEpoch(timestamp / 1000).toString("hh:mm:ss.zzz"))
                      .arg(id, 3, 16, QLatin1Char('0'))
                      .arg(QString(data.toHex().toUpper()))
                      .arg(data.size());
    qDebug()<<"id"<<id<<"id1:"<<id-0x101<<"cmd "<<handInfo[id-0x101].cmd;
    /*if (handInfo[InfoId].cmd == 0xA0) { // 如果 CMD 不为 0，表示解析成功
        message += QString(", 解析数据: CMD=%1, 状态=%2, 位置=%3, 速度=%4, 电流=%5, 触觉值=%6")
                   .arg(handInfo[InfoId].cmd)
                   .arg(handInfo[InfoId].status)
                   .arg(handInfo[InfoId].P)
                   .arg(handInfo[InfoId].V)
                   .arg(handInfo[InfoId].l)
                   .arg(handInfo[InfoId].F);
    }*/
    ui->textMessages->append(message);

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void MainWindow::onErrorOccurred(const QString &error)
{
    // 错误信息显示在消息显示栏
    QString message = QString("[%1] 错误: %2")
                     .arg(QDateTime::currentDateTime().toString("hh:mm:ss"))
                     .arg(error);

    ui->textMessages->append(message);

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void MainWindow::onStatusChanged(const QString &status)
{
    // 状态信息显示在消息显示栏
    QString message = QString("[%1] %2")
                     .arg(QDateTime::currentDateTime().toString("hh:mm:ss"))
                     .arg(status);

    ui->textMessages->append(message);

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void MainWindow::on_SearchButton_clicked()
{
    ui->motorIdLineEdit->clear();
    if (m_searchTimer->isActive()) {
        // 如果正在查找，停止查找
        qDebug() << "停止定时器";
        m_searchTimer->stop();
        ui->SearchButton->setText("查找设备");
        //ui->textEdit->append("=== 查找已停止 ===");
        return;
    }

    // 开始新查找
    m_currentSearchId = 0x01;
    m_searchEndId = 0xff;  // 先测试10个ID，便于观察
    m_searchData = QByteArray(1, 0xf0);

    qDebug() << "开始查找 - 起始ID:" << m_currentSearchId
             << "结束ID:" << m_searchEndId
             << "数据:" << m_searchData.toHex();

    ui->SearchButton->setText("停止查找");

    // 启动定时器，每2ms发送一帧
    m_searchTimer->start(2);

    qDebug() << "启动后定时器状态 - 活跃:" << m_searchTimer->isActive();
}

void MainWindow::sendNextSearchFrame()
{
    if (m_currentSearchId > m_searchEndId) {
        // 查找完成
        m_searchTimer->stop();
        ui->SearchButton->setText("查找设备");
        //ui->textEdit->append("=== 查找完成 ===");
        return;
    }

    quint32 id = m_currentSearchId;

    if (m_pcanManager->sendMessage(id, m_searchData)) {
        QString time = QDateTime::currentDateTime().toString("hh:mm:ss.zzz");
        ui->textMessages->append(QString("[%1] 查找 → ID: 0x%2 数据: %3")
                            .arg(time)
                            .arg(id, 0, 16)
                            .arg(QString(m_searchData.toHex(' ').toUpper())));

        m_txCount++;
        updateCounters();

    } else {
        ui->textMessages->append(QString("[错误] ID: 0x%1 发送失败").arg(id, 0, 16));
    }

    m_currentSearchId++;

    // 更新进度
    int progress = (m_currentSearchId * 100) / (m_searchEndId + 1);
    statusBar()->showMessage(QString("查找进度: %1% (0x%2/0x%3)")
                            .arg(progress)
                            .arg(m_currentSearchId, 0, 16)
                            .arg(m_searchEndId, 0, 16));
}

void MainWindow::on_bntExecute2_clicked()
{
    bool ok;
    quint32 currentTextHex = ui->Mode_comboBox->currentText().toUInt(&ok, 16);
    //qDebug() << "currentTextHex:" << currentTextHex;

    if (!ok) {
        qDebug() << "Invalid hex value in Mode_comboBox";
        return;
    }

    int electricity_num = ui->Electricity_lineEdit->text().toInt();
    //qDebug() << "electricity_num:" << electricity_num;
    // 将32位的currentTextHex分解为两个16位的数据
    quint8 elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
    quint8 elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节

    QByteArray data;
    //cmd
    data.append(currentTextHex);
    //位置
    data.append(0xFF);
    data.append(0x0F);
    //速度
    data.append(0xD0);
    data.append(0x07);
    //电流
    data.append(elenum_lowByte);
    data.append(elenum_highByte);

    // 打印结果
    qDebug() << "Data:" << data.toHex().toUpper();
    for (quint8 id = 2; id <= 6; id++)
    {
        m_pcanManager->sendMessage(id, data);
    }
    //QTimer::singleShot(5, this, &MainWindow::on_btnGetData_clicked);
}

void MainWindow::on_btnClearFault_clicked()
{
    QByteArray data;
    //cmd
    data.append(0xA5);
    for (quint8 id = 1; id <= 6; id++)
    {
        QString dataHex = data.toHex().toUpper();
        // 发送消息
        if (m_pcanManager->sendMessage(id, data)) {
            QString message = QString("[%1] 发送 → ID: 0x%2, 数据: %3")
                             .arg(QDateTime::currentDateTime().toString("hh:mm:ss.zzz"))
                             .arg(id, 3, 16, QLatin1Char('0'))
                             .arg(dataHex);
            ui->textMessages->append(message);

            // 自动滚动到底部
            QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
            scrollbar->setValue(scrollbar->maximum());
        }
    }
}

void MainWindow::on_btnRestoration_clicked()
{
    QByteArray data;
    //cmd
    data.append(0xAA);
    //位置
    data.append(static_cast<char>(0x00));
    data.append(static_cast<char>(0x00));
    //速度
    data.append(0xD0);
    data.append(0x07);
    //电流
    data.append(0x08);
    data.append(0x3E);

    // 打印结果
    qDebug() << "Data:" << data.toHex().toUpper();
    for (quint8 id = 1; id <= 6; id++)
    {
        m_pcanManager->sendMessage(id, data);
    }
}

void MainWindow::on_bntExecute1_clicked()
{
    bool ok;
    quint32 currentTextHex = ui->Mode_comboBox->currentText().toUInt(&ok, 16);
   // qDebug() << "currentTextHex:" << currentTextHex;

    if (!ok) {
        qDebug() << "Invalid hex value in Mode_comboBox";
        return;
    }

    int electricity_num = ui->Electricity_lineEdit->text().toInt();
   // qDebug() << "electricity_num:" << electricity_num;

    // 将32位的currentTextHex分解为两个16位的数据
    quint8 elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
    quint8 elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节


    QByteArray data;
    //cmd
    data.append(currentTextHex);
    //位置
    data.append(0xFF);
    data.append(0x0F);
    //速度
    data.append(0xD0);
    data.append(0x07);
    //电流
    data.append(elenum_lowByte);
    data.append(elenum_highByte);

    // 打印结果
    qDebug() << "Data:" << data.toHex().toUpper();
    quint8 id = 1;
    m_pcanManager->sendMessage(id, data);

}

void MainWindow::on_btnGetData_clicked()
{
    QByteArray data;
    //cmd
    data.append(0xA0);
    for (quint8 id = 2; id <= 6; id++)
    {
        m_pcanManager->sendMessage(id, data);
    }

    //QTimer::singleShot(1500, this, &MainWindow::on_btnRestoration_clicked);
}

void MainWindow::on_btnGetTrabel_clicked()
{
    QByteArray data;
    //cmd
    data.append(0xAB);
    for (quint8 id = 1; id <= 6; id++)
    {
        m_pcanManager->sendMessage(id, data);
    }

    data[0] = 0xAE;
    for (quint8 id = 1; id <= 6; id++)
    {
        m_pcanManager->sendMessage(id, data);
    }

    data[0] = 0xB0;
    for (quint8 id = 1; id <= 6; id++)
    {
        m_pcanManager->sendMessage(id, data);
    }

    QThread::msleep(100);//100ms
    TravelDataWrit();
}

double calculate_L_exp_safe(double L_real, double S_exp,int P_exp, int P_real)
{
    double N = 4095;
    double add = (double)S_exp * ((double)P_exp - (double)P_real)/N;
    qDebug()<<"(double)P_exp - (double)P_real:"<<(double)P_exp - (double)P_real<<"((double)P_exp - (double)P_real)/(double)4095:"<<((double)P_exp - (double)P_real)/(double)4095<<"(double)S_exp * ((double)P_exp - (double)P_real)/N:"<<(double)S_exp * ((double)P_exp - (double)P_real)/N;

    double L_exp = (double)L_real + add;
    qDebug()<<"L_real:"<<L_real<<"S_exp:"<<S_exp<<"P_exp:"<<P_exp<<"P_real:"<<P_real;
    qDebug()<<"L_exp"<<L_exp<<"add:"<<add;
    return L_exp;
}

void MainWindow::TravelDataWrit()
{
    ui->edit_maxTravel1->setText(QString::number(travel[0].H_real));
    ui->edit_maxTravel2->setText(QString::number(travel[1].H_real));
    ui->edit_maxTravel3->setText(QString::number(travel[2].H_real));
    ui->edit_maxTravel4->setText(QString::number(travel[3].H_real));
    ui->edit_maxTravel5->setText(QString::number(travel[4].H_real));
    ui->edit_maxTravel6->setText(QString::number(travel[5].H_real));

    ui->edit_Travel1->setText(QString::number(travel[0].S_real));
    ui->edit_Travel2->setText(QString::number(travel[1].S_real));
    ui->edit_Travel3->setText(QString::number(travel[2].S_real));
    ui->edit_Travel4->setText(QString::number(travel[3].S_real));
    ui->edit_Travel5->setText(QString::number(travel[4].S_real));
    ui->edit_Travel6->setText(QString::number(travel[5].S_real));

    ui->edit_minTravel1->setText(QString::number(travel[0].L_real));
    ui->edit_minTravel2->setText(QString::number(travel[1].L_real));
    ui->edit_minTravel3->setText(QString::number(travel[2].L_real));
    ui->edit_minTravel4->setText(QString::number(travel[3].L_real));
    ui->edit_minTravel5->setText(QString::number(travel[4].L_real));
    ui->edit_minTravel6->setText(QString::number(travel[5].L_real));
}

void MainWindow::on_btnSetTrabel_clicked()
{
    if(ui->checkBox_ant->isChecked())
    {
        for (quint8 i = 0; i <= 5; i++)
        {
            QByteArray data;
            data.append(0xB1);  // 命令字

            // 直接内存拷贝，保持原始字节顺序
            uint32_t value = travel_ant[i].L_exp;
            data.append(reinterpret_cast<const char*>(&value), sizeof(value));

            qDebug() << "travel_ant[" << i << "].L_exp =" << travel_ant[i].L_exp;
            m_pcanManager->sendMessage(i + 1, data);
            qDebug() << "发送的数据:" << data.toHex();
        }

        QThread::msleep(100);//100ms

        for (quint8 i = 0; i <= 5; i++)
        {
            QByteArray data;
            data.append(0xAC);  // 命令字

            // 直接内存拷贝，保持原始字节顺序
            uint32_t value = travel_ant[i].S_exp;
            data.append(reinterpret_cast<const char*>(&value), sizeof(value));

            qDebug() << "travel_ant[" << i << "].S_exp =" << travel_ant[i].S_exp;
            m_pcanManager->sendMessage(i + 1, data);
            qDebug() << "发送的数据:" << data.toHex();
        }
    }
    else
    {
        for (quint8 i = 0; i <= 5; i++)
        {
            QByteArray data;
            data.append(0xB1);  // 命令字

            // 直接内存拷贝，保持原始字节顺序
            uint32_t value = travel[i].L_exp;
            data.append(reinterpret_cast<const char*>(&value), sizeof(value));

            qDebug() << "travel[" << i << "].L_exp =" << travel[i].L_exp;
            m_pcanManager->sendMessage(i + 1, data);
            qDebug() << "发送的数据:" << data.toHex();
        }

        QThread::msleep(100);//100ms

        for (quint8 i = 0; i <= 5; i++)
        {
            QByteArray data;
            data.append(0xAC);  // 命令字

            // 直接内存拷贝，保持原始字节顺序
            uint32_t value = travel[i].S_exp;
            data.append(reinterpret_cast<const char*>(&value), sizeof(value));

            qDebug() << "travel[" << i << "].S_exp =" << travel[i].S_exp;
            m_pcanManager->sendMessage(i + 1, data);
            qDebug() << "发送的数据:" << data.toHex();
        }
    }

}

void MainWindow::setLow()
{
    QByteArray data;
    data.append(0xB9);
    for (quint8 i = 1; i <= 6; i++)
    {
        m_pcanManager->sendMessage(i, data);
    }
}
void MainWindow::on_btnBack_clicked()
{
    if(ui->checkBox_ant->isChecked())
    {
        uint16_t back_diff;
        // 打印结果
        //qDebug() << "Data:" << data.toHex().toUpper();
        for (quint8 id = 2; id <= 6; id++)
        {
            QByteArray data;
            //cmd
            data.append(0xAA);

            //位置
            back_diff = travel_ant[id-1].P_real - travel_ant[id-1].P_exp;
            data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));

            //速度
            data.append(0xD0);
            data.append(0x07);
            //电流
            data.append(0x08);
            data.append(0x3E);

            m_pcanManager->sendMessage(id, data);
            qDebug() << "back_diff:" << back_diff<< "P_real:" << travel_ant[id-1].P_real<< "P_exp:" << travel_ant[id-1].P_exp;
        }
    }
    else
    {
        uint16_t back_diff;
        // 打印结果
        //qDebug() << "Data:" << data.toHex().toUpper();
        for (quint8 id = 2; id <= 6; id++)
        {
            QByteArray data;
            //cmd
            data.append(0xAA);

            //位置
            back_diff = travel[id-1].P_real - travel[id-1].P_exp;
            data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));

            //速度
            data.append(0xD0);
            data.append(0x07);
            //电流
            data.append(0x08);
            data.append(0x3E);

            m_pcanManager->sendMessage(id, data);
            qDebug() << "back_diff:" << back_diff<< "P_real:" << travel[id-1].P_real<< "P_exp:" << travel[id-1].P_exp;
        }
    }
    //QTimer::singleShot(1500, this, &MainWindow::setLow);
}

void MainWindow::on_btnSetLow_clicked()
{
    if(ui->checkBox_ant->isChecked())
    {
        //设置下限
        QByteArray data;
        data.append(0xB9);
        for (quint8 i = 2; i <= 6; i++)
        {
            m_pcanManager->sendMessage(i, data);
        }

        QThread::msleep(100);//100ms

        //设置行程
        for (quint8 i = 1; i <= 5; i++)
        {
            QByteArray data;
            data.append(0xAC);  // 命令字

            // 直接内存拷贝，保持原始字节顺序
            uint32_t value = travel_ant[i].S_exp;
            data.append(reinterpret_cast<const char*>(&value), sizeof(value));

            qDebug() << "travel_ant[" << i << "].S_exp =" << travel_ant[i].S_exp;
            m_pcanManager->sendMessage(i + 1, data);
            qDebug() << "发送的数据:" << data.toHex();
        }
    }
    else
    {
        //设置下限
        QByteArray data;
        data.append(0xB9);
        for (quint8 i = 2; i <= 6; i++)
        {
            m_pcanManager->sendMessage(i, data);
        }

        QThread::msleep(100);//100ms

        //设置行程
        for (quint8 i = 1; i <= 5; i++)
        {
            QByteArray data;
            data.append(0xAC);  // 命令字

            // 直接内存拷贝，保持原始字节顺序
            uint32_t value = travel[i].S_exp;
            data.append(reinterpret_cast<const char*>(&value), sizeof(value));

            qDebug() << "travel[" << i << "].S_exp =" << travel[i].S_exp;
            m_pcanManager->sendMessage(i + 1, data);
            qDebug() << "发送的数据:" << data.toHex();
        }
    }
}


void MainWindow::on_btnGetData_1_clicked()
{
    QByteArray data;
    //cmd
    data.append(0xA0);
    m_pcanManager->sendMessage(1, data);
}

void MainWindow::on_btnBack_1_clicked()
{
    if(ui->checkBox_ant->isChecked())
    {
        uint16_t back_diff;
        // 打印结果
        //qDebug() << "Data:" << data.toHex().toUpper();

        QByteArray data;
        //cmd
        data.append(0xAA);

        //位置
        back_diff = travel_ant[0].P_real - travel_ant[0].P_exp;
        data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));

        //速度
        data.append(0xD0);
        data.append(0x07);
        //电流
        data.append(0x08);
        data.append(0x3E);

        m_pcanManager->sendMessage(1, data);
        qDebug() << "back_diff:" << back_diff<< "P_real:" << travel_ant[0].P_real<< "P_exp:" << travel_ant[0].P_exp;

    }
    else
    {
        uint16_t back_diff;
        // 打印结果
        //qDebug() << "Data:" << data.toHex().toUpper();
        QByteArray data;
        //cmd
        data.append(0xAA);

        //位置
        back_diff = travel[0].P_real - travel[0].P_exp;
        data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));

        //速度
        data.append(0xD0);
        data.append(0x07);
        //电流
        data.append(0x08);
        data.append(0x3E);

        m_pcanManager->sendMessage(1, data);
        qDebug() << "back_diff:" << back_diff<< "P_real:" << travel[0].P_real<< "P_exp:" << travel[0].P_exp;
    }
}

void MainWindow::on_btnSetLow_1_clicked()
{
    if(ui->checkBox_ant->isChecked())
    {
        //设置下限
        QByteArray data;
        data.append(0xB9);
        m_pcanManager->sendMessage(1, data);


        QThread::msleep(100);//100ms

        //设置行程
        data.clear();
        data.append(0xAC);  // 命令字
        // 直接内存拷贝，保持原始字节顺序
        uint32_t value = travel_ant[0].S_exp;
        data.append(reinterpret_cast<const char*>(&value), sizeof(value));
        qDebug() << "travel_ant[0].S_exp =" << travel_ant[0].S_exp;
        m_pcanManager->sendMessage(1, data);
        qDebug() << "发送的数据:" << data.toHex();
    }
    else
    {
        //设置下限
        QByteArray data;
        data.append(0xB9);
        m_pcanManager->sendMessage(1, data);

        QThread::msleep(100);//100ms

        //设置行程
        data.clear();
        data.append(0xAC);  // 命令字
        // 直接内存拷贝，保持原始字节顺序
        uint32_t value = travel[0].S_exp;
        data.append(reinterpret_cast<const char*>(&value), sizeof(value));
        qDebug() << "travel[0].S_exp =" << travel[0].S_exp;
        m_pcanManager->sendMessage(1, data);
        qDebug() << "发送的数据:" << data.toHex();
    }
}

void MainWindow::setupInitialValues()
{
    ui->baudRateComboBox->clear();
    ui->baudRateComboBox->addItems(QStringList() << "9600" << "19200" << "38400" << "57600" << "115200");
    ui->baudRateComboBox->setCurrentText("115200");
    //ui->sendIntervalSpinBox->setRange(100, 10000); // 100ms到10秒

    ui->disconnectButton->setEnabled(false);
}


QStringList MainWindow::getAvailableSerialPorts()
{
    QStringList ports;
    QList<QSerialPortInfo> portList = QSerialPortInfo::availablePorts();

    for (const QSerialPortInfo &info : portList) {
        // 确保只返回端口名，不添加任何描述
        ports << info.portName();
    }

    return ports;
}

void MainWindow::refreshSerialPorts()
{
    QString currentSelection = ui->portComboBox->currentText();

   ui->portComboBox->clear();
   QStringList ports = getAvailableSerialPorts();
   ui->portComboBox->addItems(ports);

   // 尝试恢复之前的选择
   if (!currentSelection.isEmpty()) {
       int index = ui->portComboBox->findText(currentSelection);
       if (index >= 0) {
           ui->portComboBox->setCurrentIndex(index);
       } else if (!ports.isEmpty()) {
           // 如果之前的选择不存在，选择第一个
           ui->portComboBox->setCurrentIndex(0);
       }
   } else if (!ports.isEmpty()) {
       // 如果没有选择且列表不为空，选择第一个
       ui->portComboBox->setCurrentIndex(0);
   }
}

void MainWindow::appendLog(const QString &message, bool isError)
{
    QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
    QString logMessage;

    if (isError) {
        logMessage = QString("[%1] <font color='red'>%2</font>").arg(timestamp, message);
    } else {
        logMessage = QString("[%1] <font color='blue'>%2</font>").arg(timestamp, message);
    }

    ui->logTextEdit->append(logMessage);

    QScrollBar *scrollbar = ui->logTextEdit->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void MainWindow::onConnectionStatusChanged_RTU(bool connected)
{
    ui->connectButton->setEnabled(!connected);
    ui->disconnectButton->setEnabled(connected);

    if (connected) {
        ui->statusLabel->setText("已连接");
        ui->statusLabel->setStyleSheet("color: green; font-weight: bold;");
    } else {
        ui->statusLabel->setText("未连接");
        ui->statusLabel->setStyleSheet("color: red;");
    }
}

// 辅助函数：获取 Modbus 错误描述
QString MainWindow::getModbusErrorDescription(quint8 errorCode)
{
    switch (errorCode) {
    case 0x01:
        return "非法功能码 - 设备不支持请求的功能";
    case 0x02:
        return "非法数据地址 - 请求的地址不存在";
    case 0x03:
        return "非法数据值 - 请求的值超出范围";
    case 0x04:
        return "从站设备故障 - 执行请求时发生错误";
    case 0x05:
        return "确认 - 请求需要较长的处理时间";
    case 0x06:
        return "从站设备忙 - 设备正在处理其他命令";
    case 0x07:
        return "否定确认 - 无法执行编程功能";
    case 0x08:
        return "内存奇偶错误 - 检测到内存错误";
    case 0x0A:
        return "网关路径不可用";
    case 0x0B:
        return "网关目标设备无响应";
    default:
        return QString("未知错误码: 0x%1").arg(errorCode, 2, 16, QLatin1Char('0'));
    }
}

void MainWindow::parse12ChannelPressureData(const ModbusResponse &response)
{
    if (response.functionCode != MODBUS_READ_HOLDING_REGISTERS) {
            return;
        }

        // 检查是否是12通道数据格式
        if (response.data.length() != 48) {
            qDebug() << "❌ 不是12通道数据，数据长度:" << response.data.length();
            return;
        }

        qDebug() << "🎯 开始解析12通道压力数据";

        const int CHANNEL_COUNT = 12;
        const int BYTES_PER_CHANNEL = 4;

        QString analysis = "12通道压力传感器数据:\n";
//        analysis += QString("从站: %1, 数据长度: %2字节\n").arg(response.slaveAddress).arg(response.data.length());

        // 定义特殊值常量
        const quint32 INVALID_DATA = 0xFFFFFFFF;
        const quint32 SPECIAL_STATUS = 0xFFFFFFFB;

        // 解析12个通道的测量值
        for (int channel = 0; channel < CHANNEL_COUNT; ++channel) {
            int byteOffset = channel * BYTES_PER_CHANNEL;

            if (byteOffset + 4 > response.data.length()) {
                break;
            }

            // 读取4字节的值 (大端序)
            qint32 value = 0;
            for (int i = 0; i < 4; ++i) {
                value = (value << 8) | static_cast<quint8>(response.data.at(byteOffset + i));
            }

            // 转换为无符号进行比较
            quint32 unsignedValue = static_cast<quint32>(value);

            QString status;
            QString valueStr;

            if (unsignedValue == INVALID_DATA) {
                status = "❌ 无效数据";
                valueStr = "N/A";
            } else if (unsignedValue == SPECIAL_STATUS) {
                status = "⚠️ 特殊状态";
                valueStr = "SPECIAL";
            } else {
                status = "✅ 正常数据";
                valueStr = QString::number(value);
            }

            analysis += QString("  通道%1: %2 %3\n")
                       .arg(channel + 1, 2)
                       .arg(valueStr)
                       //.arg(unsignedValue, 8, 16, QLatin1Char('0'))
                       .arg(status);

            // 更新UI显示
            updatePressureDisplay(channel + 1, value, status);
        }

        //appendLog(analysis);

        // 在状态栏显示
        //statusBar()->showMessage(QString("12通道压力数据已更新"), 3000);
}

void MainWindow::updatePressureDisplay(int channel, qint32 value, const QString &status)
{
    switch (channel)
    {
    case 1:
        ui->RID1Edit->setText(QString::number(value));
    break;
    case 2:
        ui->RID2Edit->setText(QString::number(value));
    break;
    case 3:
        ui->RID3Edit->setText(QString::number(value));
    break;
    case 4:
        ui->RID4Edit->setText(QString::number(value));
    break;
    case 5:
        ui->RID5Edit->setText(QString::number(value));
    break;
    case 6:
        ui->LID1Edit->setText(QString::number(value));
    break;
    case 7:
        ui->LID2Edit->setText(QString::number(value));
    break;
    case 8:
        ui->LID3Edit->setText(QString::number(value));
    break;
    case 9:
        ui->LID4Edit->setText(QString::number(value));
    break;
    case 10:
        ui->LID5Edit->setText(QString::number(value));
    break;
    }
    qDebug() << "压力通道" << channel << ":" << value << "-" << status;
}

quint16 MainWindow::calculateCRC(const QByteArray &data)
{
    quint16 crc = 0xFFFF;

    for (int i = 0; i < data.length(); ++i) {
        crc ^= static_cast<quint8>(data.at(i));

        for (int j = 0; j < 8; ++j) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = crc >> 1;
            }
        }
    }

    return crc;
}

bool MainWindow::validateCRC(const QByteArray &data)
{
    if (data.length() < 2) return false;

    QByteArray dataWithoutCRC = data.left(data.length() - 2);
    quint16 receivedCRC = (static_cast<quint8>(data.at(data.length() - 2)) << 8) |
                         static_cast<quint8>(data.at(data.length() - 1));

    return calculateCRC(dataWithoutCRC) == receivedCRC;
}

// 辅助函数：字节数组转寄存器数组
QVector<quint16> MainWindow::byteArrayToRegisterVector(const QByteArray &data)
{
    QVector<quint16> registers;

    if (data.length() % 2 != 0) {
        return registers;
    }

    for (int i = 0; i < data.length(); i += 2) {
        quint16 value = (static_cast<quint8>(data.at(i)) << 8) | static_cast<quint8>(data.at(i + 1));
        registers.append(value);
    }

    return registers;
}

void MainWindow::onResponseReceived_RTU(const ModbusResponse &response)
{
    QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss.zzz");
    QString logMessage;

    // 基础信息
//    logMessage = QString("[%1] RTU响应 - 从站: %2, 功能码: 0x%3")
//                .arg(timestamp)
//                .arg(response.slaveAddress)
//                .arg(response.functionCode, 2, 16, QLatin1Char('0'));

    switch (response.functionCode)
    {
    case MODBUS_READ_HOLDING_REGISTERS:
        if (response.data.length() == 48)
        {
            parse12ChannelPressureData(response);
        }
        break;
    case MODBUS_WRITE_SINGLE_COIL:
    case MODBUS_READ_COILS:
    case MODBUS_READ_DISCRETE_INPUTS:
    case MODBUS_READ_INPUT_REGISTERS:
    case MODBUS_WRITE_SINGLE_REGISTER:
    case MODBUS_WRITE_MULTIPLE_COILS:
    case MODBUS_WRITE_MULTIPLE_REGISTERS:
    break;
    }
    // 显示原始数据
//    QString hexData = byteArrayToHexString(response.data);
//    logMessage += "<br><font color='gray'>原始数据: " + hexData + "</font>";

    ui->logTextEdit->append(logMessage);

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->logTextEdit->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void MainWindow::onErrorOccurred_RTU(const QString &error)
{
    appendLog("错误: " + error, true);
}

void MainWindow::on_refreshPortsButton_clicked()
{
    // 立即给用户反馈
    ui->refreshPortsButton->setEnabled(false);
    ui->refreshPortsButton->setText("扫描中...");
    QApplication::processEvents();  // 关键：立即处理UI事件

    appendLog("刷新串口列表...");
    refreshSerialPorts();

    // 恢复按钮状态
    ui->refreshPortsButton->setEnabled(true);
    ui->refreshPortsButton->setText("刷新串口");
}

void MainWindow::on_connectButton_clicked()
{
    QString portSelection = ui->portComboBox->currentText();
    if (portSelection.isEmpty()) {
        QMessageBox::warning(this, "警告", "请选择串口");
        return;
    }

    QString portName = portSelection.split(" -").first().trimmed();
    int baudRate = ui->baudRateComboBox->currentText().toInt();

    appendLog(QString("连接: %1, 波特率: %2").arg(portName).arg(baudRate));

    if (m_modbus->openPort(portName, baudRate)) {
        update485ButtonStates();
        appendLog(QString("成功连接到: %1").arg(portName));
    }
}

void MainWindow::on_disconnectButton_clicked()
{
    m_modbus->closePort();
    update485ButtonStates();
    appendLog("断开连接");
}

// 新增：十六进制字符串转字节数组
QByteArray MainWindow::hexStringToByteArray(const QString &hexString)
{
    QByteArray byteArray;
    QString cleanString = hexString.trimmed();

    // 移除空格、0x前缀等
    cleanString.remove(' ');
    cleanString.remove("0x");
    cleanString.remove("0X");

    // 确保长度为偶数
    if (cleanString.length() % 2 != 0) {
        cleanString.prepend('0');
    }

    // 转换为字节数组
    for (int i = 0; i < cleanString.length(); i += 2) {
        bool ok;
        QString byteString = cleanString.mid(i, 2);
        quint8 byte = byteString.toUShort(&ok, 16);
        if (ok) {
            byteArray.append(byte);
        } else {
            appendLog("错误: 无效的十六进制数据: " + byteString, true);
            return QByteArray();
        }
    }

    return byteArray;
}

// 新增：字节数组转十六进制字符串
QString MainWindow::byteArrayToHexString(const QByteArray &data)
{
    return data.toHex(' ').toUpper();
}

void MainWindow::on_sendDataButton_clicked()
{
    if (!m_modbus->isConnected()) {
        appendLog("错误: 请先连接串口", true);
        return;
    }

    QString dataToSend = ui->sendDataEdit->text().trimmed();
    if (dataToSend.isEmpty()) {
        appendLog("错误: 请输入要发送的数据", true);
        return;
    }

    // 根据格式选择转换方式
    QByteArray sendData;
    if (ui->hexFormatRadio->isChecked()) {
        // 十六进制格式
        sendData = hexStringToByteArray(dataToSend);
        if (sendData.isEmpty()) {
            return; // 转换失败已在函数中记录日志
        }
    } else {
        // 文本格式
        sendData = dataToSend.toUtf8();
    }

    // 显示发送的数据
    QString logMessage;
    if (ui->hexFormatRadio->isChecked()) {
        logMessage = QString("发送数据 [HEX]: %1").arg(byteArrayToHexString(sendData));
    } else {
        logMessage = QString("发送数据 [TEXT]: %1").arg(dataToSend);
    }
    appendLog(logMessage);

    // 实际发送数据
    if (m_modbus->sendRawData(sendData)) {
        appendLog("数据发送成功");
    } else {
        appendLog("数据发送失败", true);
    }
}

void MainWindow::on_clearLogButton_clicked()
{
    ui->logTextEdit->clear();
}

// 开始定时发送
void MainWindow::startTimerSend()
{
    m_sendCount = 0;
    //m_sendInterval = ui->sendIntervalSpinBox->value();
    m_sendTimer->setInterval(m_sendInterval);

    // 更新UI
    ui->btnGetBSQJNData->setText("停止");
    ui->btnGetBSQJNData->setStyleSheet("background-color: red; color: white; border: none;");

    m_sendTimer->start();

//    appendLog(QString("开始定时发送，间隔: %1ms")
//             .arg(m_sendInterval));
}

// 停止定时发送
void MainWindow::stopTimerSend()
{
    m_sendTimer->stop();
    ui->btnGetBSQJNData->setText("获取压力值");
    ui->btnGetBSQJNData->setStyleSheet("");
//    appendLog(QString("停止定时发送，总共发送: %1 次").arg(m_sendCount));
}

// 定时发送数据
void MainWindow::sendTimerData()
{
    if (!m_modbus->isConnected()) {
        stopTimerSend();
        appendLog("错误: 连接已断开，停止定时发送", true);
        return;
    }

    // 构建12通道压力数据请求
    ModbusRequest request;
    request.slaveAddress = 0x01;  // 从站地址
    request.functionCode = MODBUS_READ_HOLDING_REGISTERS;
    request.transactionId = m_modbus->getNextTransactionId();  // 使用公共方法

    // 设置要读取的寄存器：起始地址0x01F4(500)，数量0x0018(24个寄存器)
    request.data.append(static_cast<char>(0x01));  // 起始地址高字节
    request.data.append(static_cast<char>(0xF4));  // 起始地址低字节
    request.data.append(static_cast<char>(0x00));  // 数量高字节
    request.data.append(static_cast<char>(0x18));  // 数量低字节 (24个寄存器 = 48字节数据)

    if (m_modbus->sendRequest(request)) {
        m_sendCount++;

    } else {
        appendLog("❌ 压力数据请求发送失败", true);
    }
}

void MainWindow::on_btnGetBSQJNData_clicked(bool checked)
{
    if (!m_modbus->isConnected())
    {
        appendLog("错误: 请先连接串口", true);
        return;
    }
    if(checked)
    {
        ui->zeroCalibrationbtn->setEnabled(false);
        startTimerSend();
    }
    else
    {
        ui->zeroCalibrationbtn->setEnabled(true);
        stopTimerSend();
    }
}

void MainWindow::on_zeroCalibrationbtn_clicked()
{
    if (!m_modbus->isConnected()) {
        appendLog("错误: 连接已断开", true);
        return;
    }
    // 构建零点校准请求
    ModbusRequest request;
    request.slaveAddress = 0x01;  // 从站地址
    request.functionCode = MODBUS_WRITE_SINGLE_COIL;
    request.transactionId = m_modbus->getNextTransactionId();  // 使用公共方法

    // 设置要读取的寄存器：起始地址0x01F4(500)，数量0x0018(24个寄存器)
    request.data.append(static_cast<char>(0x00));  // 起始地址高字节
    request.data.append(static_cast<char>(0x0C));  // 起始地址低字节
    request.data.append(static_cast<char>(0xFF));  // 数量高字节
    request.data.append(static_cast<char>(0x00));  // 数量低字节 (24个寄存器 = 48字节数据)
     if (!m_modbus->sendRequest(request))
     {
        qDebug()<<"零点校准失败";
     }
}

void MainWindow::on_repotFeelingrbtn_clicked()
{
    //设置主动上报
    QByteArray data;
    data.append(0xEE);
    uint16_t value = 0x46;
    data.append(reinterpret_cast<const char*>(&value), sizeof(value));
    for (quint8 i = 1; i <= 6; i++)
    {
        m_pcanManager->sendMessage(i, data);
    }

}


void MainWindow::on_tab2Executebtn_clicked()
{
    bool ok;
    quint32 currentTextHex = ui->tab2ModecomboBox->currentText().toUInt(&ok, 16);
    //qDebug() << "currentTextHex:" << currentTextHex;

    if (!ok) {
        qDebug() << "Invalid hex value in tab2ModecomboBox";
        return;
    }

    int electricity_num = ui->tab2EleEdit->text().toInt();
    //qDebug() << "electricity_num:" << electricity_num;
    // 将32位的currentTextHex分解为两个16位的数据
    quint8 elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
    quint8 elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节

    QByteArray data;
    //cmd
    data.append(currentTextHex);
    //位置
    data.append(0xFF);
    data.append(0x0F);
    //速度
    data.append(0xD0);
    data.append(0x07);
    //电流
    data.append(elenum_lowByte);
    data.append(elenum_highByte);

    // 打印结果
    qDebug() << "Data:" << data.toHex().toUpper();
    for (quint8 id = 2; id <= 6; id++)
    {
        m_pcanManager->sendMessage(id, data);
    }
}

void MainWindow::on_tab2Resetbtn_clicked()
{
    on_btnRestoration_clicked();
}

void MainWindow::on_stopRepotFeelingrbtn_clicked()
{
    //设置主动上报
    QByteArray data;
    data.append(0xEE);
    uint16_t value = 0x00;
    data.append(reinterpret_cast<const char*>(&value), sizeof(value));
    for (quint8 i = 1; i <= 6; i++)
    {
        m_pcanManager->sendMessage(i, data);
    }
}
