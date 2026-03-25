#include "mainwindow.h"
#include "ui_mainwindow.h"
#include <QButtonGroup>
#include <QDateTime>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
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
    , m_FdataTimer(new QTimer(this))
    ,m_sendTimer(new QTimer(this))
    ,m_sendInterval(100)          // 默认70ms
    ,m_sendCount(0)                  // 发送计数
{
    ui->setupUi(this);

    // 设置窗口标题
    setWindowTitle("0611 出厂一致性标定工具");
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
    // 设置获取触觉传感器数据定时器
    m_FdataTimer->setInterval(100);
    connect(m_FdataTimer, &QTimer::timeout, this, &MainWindow::sendTimerFData);


    // 在启动时显示欢迎信息
    PrintLog(QString("[%1] 欢迎使用 0611出厂一致性标定工具")
                            .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
    PrintLog(QString("[%1] 请先点击\"打开PCAN\"按钮")
                            .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));


    // 初始扫描串口
    refreshSerialPorts();
}

MainWindow::~MainWindow()
{
    delete ui;
}

void MainWindow::enqueueMessage(quint32 id, const QByteArray &data)
{
    // 将数据帧添加到队列
    m_sendQueue.enqueue(qMakePair(id, data));

    // 如果当前没有等待回复，则立即发送第一帧
    if (!m_isWaitingForResponse) {
        sendNextMessage();
    }
}

void MainWindow::sendNextMessage()
{
    if (m_sendQueue.isEmpty()) {
        m_isWaitingForResponse = false;
        return;
    }

    QPair<quint32, QByteArray> nextMessage = m_sendQueue.dequeue();
    quint32 id = nextMessage.first;
    QByteArray data = nextMessage.second;

    if (m_pcanManager->sendMessage(id, data)) {
        m_isWaitingForResponse = true;

        // 启动超时定时器
        QTimer::singleShot(1000, this, [this]() {
            if (m_isWaitingForResponse) {
                qDebug() << "超时未收到回复，尝试发送下一帧";
                m_isWaitingForResponse = false;
                sendNextMessage();
            }
        });

        qDebug() << "T:" << id << ", " << data.toHex().toUpper();
        QString message = QString("[%1] T: 0x%2, %3")
                         .arg(QDateTime::currentDateTime().toString("hh:mm:ss.zzz"))
                         .arg(id, 3, 16, QLatin1Char('0'))
                         .arg(QString(data.toHex().toUpper()));
        PrintLog(message);
    } else {
        qDebug() << "发送失败 → ID:" << id;
        sendNextMessage();
    }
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
    ui->groupBox_12->setEnabled(initialized);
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
    F_timer = new QTimer(this);
    connect(F_timer, &QTimer::timeout, this, &MainWindow::onFTimerTimeout);

    // 创建按钮组并设置互斥
    QButtonGroup *buttonGroup = new QButtonGroup(this);
    buttonGroup->addButton(ui->leftHandCheckBox);
    buttonGroup->addButton(ui->rightHandCheckBox);
    buttonGroup->setExclusive(true); // 设置互斥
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

void MainWindow::updataFvalData(void)
{
    // 验证CAN ID
    bool ok;
    quint32 id = ui->editCanId->text().toUInt(&ok, 16);
    if (!ok || id > 0x7FF) {
        QMessageBox::warning(this, "输入错误", "CAN ID必须是0-0x7FF之间的16进制数");
        ui->editCanId->setFocus();
        return;
    }


    if(ui->leftHandCheckBox->isChecked())
    {
        switch (id)
        {
        case 2:
            fval1.append(FData_t[0].add);
            adc1.append(BSQJNData[0]);
            break;
        case 3:
            fval2.append(FData_t[2]. add);
            adc2.append(BSQJNData[1]);
            break;
        case 4:
            fval3.append(FData_t[3]. add);
            adc3.append(BSQJNData[2]);
            break;
        case 5:
            fval4.append(FData_t[4]. add);
            adc4.append(BSQJNData[3]);
            break;
        case 6:
            fval5.append(FData_t[5]. add);
            adc5.append(BSQJNData[4]);
            break;
        default:
            break;
        }
    }
    else if(ui->rightHandCheckBox->isChecked())
    {
        switch (id)
        {
        case 2:
            fval1.append(FData_t[0]. add);
            adc1.append(BSQJNData[5]);
            break;
        case 3:
            fval2.append(FData_t[2]. add);
            adc2.append(BSQJNData[6]);
            break;
        case 4:
            fval3.append(FData_t[3]. add);
            adc3.append(BSQJNData[7]);
            break;
        case 5:
            fval4.append(FData_t[4]. add);
            adc4.append(BSQJNData[8]);
            break;
        case 6:
            fval5.append(FData_t[5]. add);
            adc5.append(BSQJNData[9]);
            break;
        default:
            break;
        }
    }

}

void MainWindow::clearFvalData(void)
{
    fval1.clear();
    fval2.clear();
    fval3.clear();
    fval4.clear();
    fval5.clear();

    adc1.clear();
    adc2.clear();
    adc3.clear();
    adc4.clear();
    adc5.clear();
}

void MainWindow::clearCoefficientData(void)
{
    memset(&Coefficient, 0, sizeof(Coefficient_t));
    arrayOffval.clear();
    arrayOfadc.clear();
}

void MainWindow::printFvalData(void)
{
    for (int i = 0; i < fval1.size(); ++i) {
        qDebug() << "fval1  [" << i << "]: " << fval1[i];
    }
    for (int i = 0; i < adc1.size(); ++i) {
        qDebug() << "adc1  [" << i << "]: " << adc1[i];
    }
    for (int i = 0; i < fval2.size(); ++i) {
        qDebug() << "fval2  [" << i << "]: " << fval2[i];
    }
    for (int i = 0; i < adc2.size(); ++i) {
        qDebug() << "adc2  [" << i << "]: " << adc2[i];
    }
    for (int i = 0; i < fval3.size(); ++i) {
        qDebug() << "fval3  [" << i << "]: " << fval3[i];
    }
    for (int i = 0; i < adc3.size(); ++i) {
        qDebug() << "adc3  [" << i << "]: " << adc3[i];
    }
    for (int i = 0; i < fval4.size(); ++i) {
        qDebug() << "fval4  [" << i << "]: " << fval4[i];
    }
    for (int i = 0; i < adc4.size(); ++i) {
        qDebug() << "adc4  [" << i << "]: " << adc4[i];
    }
    for (int i = 0; i < fval5.size(); ++i) {
        qDebug() << "fval5  [" << i << "]: " << fval5[i];
    }
    for (int i = 0; i < adc5.size(); ++i) {
        qDebug() << "adc5  [" << i << "]: " << adc5[i];
    }
}

QString combineSNToHexString(const SN_t& sn) {
    QString result;

    uint64_t fields[5] = {sn.n1, sn.n2, sn.n3, sn.n4, sn.n5};

    for (int i = 0; i < 5; i++) {
       uint64_t field = fields[i];

       for (int j = 5; j >= 0; j--) {
           quint8 byte = (field >> (8 * j)) & 0xFF;

           // 只保留字母、数字和基本标点
           if ((byte >= '0' && byte <= '9') ||
               (byte >= 'A' && byte <= 'Z') ||
               (byte >= 'a' && byte <= 'z') ||
               byte == ' ' || byte == '.' || byte == ',' ||
               byte == ':' || byte == ';' || byte == '!' ||
               byte == '?' || byte == '-') {
               result += QChar(byte);
           } else {
               //result += '?';  // 不可转换字符用问号代替
           }
       }
    }
    qDebug()<<"SN:"<<result;

    return result;
}

QString combineVersionsToHexString(const Versions_t& Versions) {
    QString result;

    uint64_t fields[5] = {Versions.n1, Versions.n2, Versions.n3, Versions.n4, Versions.n5};

    for (int i = 0; i < 5; i++) {
       uint64_t field = fields[i];

       for (int j = 5; j >= 0; j--) {
           quint8 byte = (field >> (8 * j)) & 0xFF;

           // 只保留字母、数字和基本标点
           if ((byte >= '0' && byte <= '9') ||
               (byte >= 'A' && byte <= 'Z') ||
               (byte >= 'a' && byte <= 'z') ||
               byte == ' ' || byte == '.' || byte == ',' ||
               byte == ':' || byte == ';' || byte == '!' ||
               byte == '?' || byte == '-') {
               result += QChar(byte);
           } else {
               //result += '?';  // 不可转换字符用问号代替
           }
       }
    }
    qDebug()<<"Versions:"<<result;
    return result;
}

void MainWindow::parseMFingerInfo(quint32 id,const QByteArray &data)
{
    uint32_t value = 0;
    int dataSize = 0;
    float result;
    QString message;
    if (data.size() < 2|| id > 6) {
        // 数据长度不足，无法解析
        return;
    }
    // 检查是否是当前发送帧的回复
    if (m_isWaitingForResponse)
    {
        m_isWaitingForResponse = false; // 清除等待标志
        sendNextMessage();              // 发送下一帧
    }
    quint32 travelValue = 0;
    // 解析 CMD 字段
    handInfo[id].cmd = (data[0] >> 0) & 0xFF;

    // 根据 CMD 的值解析其他字段
    switch (handInfo[id].cmd) {
        case 0xB2:
            if(data[1] == 0)
            {
                value = 0; // 必须清零，防止旧数据干扰
                dataSize = 4; // float固定为4字节，建议直接写4防止数组越界
                for (int i = 0; i < dataSize; i++)
                {
                    //小端序
                     value |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * i);
                }
                memcpy(&result, &value, sizeof(float));
                assignmentCoefficientData(id + 1,3,(float)(result));
                qDebug()<<"value:"<<value<<"Coefficient.n0:"<<result;
            }
            else if(data[1] == 1)
            {
                value = 0; // 必须清零，防止旧数据干扰
                dataSize = 4; // float固定为4字节，建议直接写4防止数组越界
                for (int i = 0; i < dataSize; i++)
                {
                    value |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * i);
                }
                memcpy(&result, &value, sizeof(float));
                assignmentCoefficientData(id + 1,2,result);

                qDebug()<<"value:"<<value<<"Coefficient.n1:"<<result;
            }
            else if(data[1] == 2)
            {
                value = 0; // 必须清零，防止旧数据干扰
                dataSize = 4; // float固定为4字节，建议直接写4防止数组越界
                for (int i = 0; i < dataSize; i++)
                {
                    value |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * i);

                }
                memcpy(&result, &value, sizeof(float));
                assignmentCoefficientData(id + 1,1,result);

                qDebug()<<"value:"<<value<<"Coefficient.n2:"<<result;
            }
            else if(data[1] == 3)
            {
                value = 0; // 必须清零，防止旧数据干扰
                dataSize = 4; // float固定为4字节，建议直接写4防止数组越界
                for (int i = 0; i < dataSize; i++)
                {
                    value |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * i);
                }
                memcpy(&result, &value, sizeof(float));
                assignmentCoefficientData(id + 1,0,result);

                qDebug()<<"value:"<<value<<"Coefficient.n3:"<<result;
                showCoefficientData(id + 1);
            }
        break;
        case 0xB6:
            if(data[1] == 0)
            {
                FData_t[id].fingertip   = static_cast<quint8>(data.at(2)) | (static_cast<quint8>(data.at(3)) << 8);
                FData_t[id].fingerPulp  = static_cast<quint8>(data.at(4)) | (static_cast<quint8>(data.at(5)) << 8);
                FData_t[id].add         = static_cast<quint8>(data.at(6)) | (static_cast<quint8>(data.at(7)) << 8);

//                qDebug() << "合力："<<FData_t[id]. add;
               updataFeelingEdit(id+1,FData_t[id]. add);
            }

        break;
        case 0xEE:
        case 0xA0:
        case 0xA1:
        case 0xAA:
        {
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
               switch (ui->Reduction_ratio_comboBox->currentIndex())
               {
                   case 0:
                       travel[id].P_real = handInfo[id].P;
                       break;
                   case 1:
                       travel2[id].P_real = handInfo[id].P;
                       break;
                   default:
                       break;
               }

           }

           qDebug()<<"status"<<handInfo[id].status<<"P"<<handInfo[id].P<<"V"<<handInfo[id].V<<"l"<<handInfo[id].l<<"F"<<handInfo[id].F;
           message = QString("handInfo[%1].P %2")
                            .arg(id)
                            .arg(handInfo[id].P);
           PrintLog(message);
           }
        break;
        case 0xAB:
        travelValue = static_cast<quint8>(data.at(1)) |
                             (static_cast<quint8>(data.at(2)) << 8) |
                             (static_cast<quint8>(data.at(3)) << 16) |
                             (static_cast<quint8>(data.at(4)) << 24);
        if(ui->checkBox_ant->isChecked())
        {
            travel_ant[id].S_real = travelValue;
            qDebug()<<"travel_ant["<<id<<"].S_real"<<travel_ant[id].S_real<<"   "<<travelValue;
        }
        else
        {
            switch (ui->Reduction_ratio_comboBox->currentIndex())
            {
                case 0:
                    travel[id].S_real = travelValue;
                    break;
                case 1:
                    travel2[id].S_real = travelValue;
                    break;
                default:
                    break;
            }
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
            qDebug()<<"travel_ant["<<id<<"].H_real"<<travel_ant[id].H_real<<"   "<<travelValue;
        }
        else
        {
            switch (ui->Reduction_ratio_comboBox->currentIndex())
            {
                case 0:
                    travel[id].H_real = travelValue;
                    break;
                case 1:
                    travel2[id].H_real = travelValue;
                    break;
                default:
                    break;
            }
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
            switch (ui->Reduction_ratio_comboBox->currentIndex())
            {
                case 0:
                    travel[id].L_real = travelValue;
                    break;
                case 1:
                    travel2[id].L_real = travelValue;
                    break;
                default:
                    break;
            }
        }
        break;
        case 0xE6:
        if(data[1] == 0)
        {
            SN_t. n1= static_cast<quint64>(data.at(7)) |
                    (static_cast<quint64>(data.at(6)) << 8) |
                    (static_cast<quint64>(data.at(5)) << 16) |
                    (static_cast<quint64>(data.at(4)) << 24)|
                    (static_cast<quint64>(data.at(3)) << 32)|
                    (static_cast<quint64>(data.at(2)) << 40);
        }
        if(data[1] == 1)
        {
            SN_t. n2= static_cast<quint64>(data.at(7)) |
                    (static_cast<quint64>(data.at(6)) << 8) |
                    (static_cast<quint64>(data.at(5)) << 16) |
                    (static_cast<quint64>(data.at(4)) << 24)|
                    (static_cast<quint64>(data.at(3)) << 32)|
                    (static_cast<quint64>(data.at(2)) << 40);
        }
        if(data[1] == 2)
        {
            SN_t. n3= static_cast<quint64>(data.at(7)) |
                    (static_cast<quint64>(data.at(6)) << 8) |
                    (static_cast<quint64>(data.at(5)) << 16) |
                    (static_cast<quint64>(data.at(4)) << 24)|
                    (static_cast<quint64>(data.at(3)) << 32)|
                    (static_cast<quint64>(data.at(2)) << 40);
        }
        if(data[1] == 3)
        {
            SN_t. n4= static_cast<quint64>(data.at(7)) |
                    (static_cast<quint64>(data.at(6)) << 8) |
                    (static_cast<quint64>(data.at(5)) << 16) |
                    (static_cast<quint64>(data.at(4)) << 24)|
                    (static_cast<quint64>(data.at(3)) << 32)|
                    (static_cast<quint64>(data.at(2)) << 40);
        }
        if(data[1] == 4)
        {
            SN_t. n5= static_cast<quint64>(data.at(7)) |
                    (static_cast<quint64>(data.at(6)) << 8) |
                    (static_cast<quint64>(data.at(5)) << 16) |
                    (static_cast<quint64>(data.at(4)) << 24)|
                    (static_cast<quint64>(data.at(3)) << 32)|
                    (static_cast<quint64>(data.at(2)) << 40);
        }

        SN = combineSNToHexString(SN_t);
        ui->editSN->setText(SN);
        break;
    case 0xF0:
        if((data[1] & 0x7F) == 0)
        {
            dataSize = data.size() - 2;
            Versions_t.n1 = 0;

            for (int i = 0; i < dataSize; i++) {
                Versions_t.n1 |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * (dataSize - 1 - i));
            }
            qDebug()<<"n1:"<<Versions_t. n1;
        }
        else if((data[1] & 0x7F) == 1)
        {
            dataSize = data.size() - 2;
            Versions_t.n2 = 0;

            for (int i = 0; i < dataSize; i++) {
                Versions_t.n2 |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * (dataSize - 1 - i));
            }
            qDebug()<<"n2:"<<Versions_t. n2;
        }
        else if((data[1] & 0x7F) == 2)
        {
            dataSize = data.size() - 2;
            Versions_t.n3 = 0;

            for (int i = 0; i < dataSize; i++) {
                Versions_t.n3 |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * (dataSize - 1 - i));
            }
            qDebug()<<"n3:"<<Versions_t. n3;
        }
        else if((data[1] & 0x7F) == 3)
        {
            dataSize = data.size() - 2;
            Versions_t.n4 = 0;

            for (int i = 0; i < dataSize; i++) {
                Versions_t.n4 |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * (dataSize - 1 - i));
            }
            qDebug()<<"n4:"<<Versions_t. n4;
        }
        else if((data[1] & 0x7F) == 4)
        {
            dataSize = data.size() - 2;
            Versions_t.n5 = 0;

            for (int i = 0; i < dataSize; i++) {
                Versions_t.n5 |= static_cast<uint64_t>(static_cast<quint8>(data.at(2 + i))) << (8 * (dataSize - 1 - i));
            }
            qDebug()<<"n5:"<<Versions_t. n5;
        }
        if((data[1] & 0x80) == 0x80)
        {
            Versions = combineVersionsToHexString(Versions_t);
        }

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
        PrintLog(message);
        PrintLog(QString("[%1] 可能的原因：")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
        PrintLog(QString("[%1] 1. PCAN设备未连接到USB端口")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
        PrintLog(QString("[%1] 2. 设备被其他程序占用")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
    }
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
    enqueueMessage(id, data);
}

void MainWindow::on_btnClearMessages_clicked()
{
    ui->textMessages->clear();

    // 清空后重新显示当前状态
    if (m_pcanManager->isInitialized()) {
        PrintLog(QString("[%1] 设备已连接，正在接收消息")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
    } else {
        PrintLog(QString("[%1] 设备未连接，请点击\"打开PCAN\"")
                                .arg(QDateTime::currentDateTime().toString("hh:mm:ss")));
    }
}

void MainWindow::PrintLog(QString message)
{
    ui->textMessages->append(message);

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->textMessages->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

void MainWindow::PrintLog2(QString message)
{
    ui->logTextEdit->append(message);

    // 自动滚动到底部
    QScrollBar *scrollbar = ui->logTextEdit->verticalScrollBar();
    scrollbar->setValue(scrollbar->maximum());
}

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
    QString message = QString("[%1] R:0x%2, %3")
                      .arg(QDateTime::fromMSecsSinceEpoch(timestamp / 1000).toString("hh:mm:ss.zzz"))
                      .arg(id, 3, 16, QLatin1Char('0'))
                      .arg(QString(data.toHex().toUpper()));
    //qDebug()<<"id"<<id<<"id1:"<<id-0x101<<"cmd "<<handInfo[id-0x101].cmd;
    /*if (handInfo[InfoId].cmd == 0xA0) { // 如果 CMD 不为 0，表示解析成功
        message += QString(", 解析数据: CMD=%1, 状态=%2, 位置=%3, 速度=%4, 电流=%5, 触觉值=%6")
                   .arg(handInfo[InfoId].cmd)
                   .arg(handInfo[InfoId].status)
                   .arg(handInfo[InfoId].P)
                   .arg(handInfo[InfoId].V)
                   .arg(handInfo[InfoId].l)
                   .arg(handInfo[InfoId].F);
    }*/
    PrintLog(message);
}

void MainWindow::onErrorOccurred(const QString &error)
{
    // 错误信息显示在消息显示栏
    QString message = QString("[%1] 错误: %2")
                     .arg(QDateTime::currentDateTime().toString("hh:mm:ss"))
                     .arg(error);

    PrintLog(message);
}

void MainWindow::onStatusChanged(const QString &status)
{
    // 状态信息显示在消息显示栏
    QString message = QString("[%1] %2")
                     .arg(QDateTime::currentDateTime().toString("hh:mm:ss"))
                     .arg(status);

    PrintLog(message);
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

    ui->SearchButton->setText("停止查找");

    // 启动定时器，每2ms发送一帧
    m_searchTimer->start(2);

    //qDebug() << "启动后定时器状态 - 活跃:" << m_searchTimer->isActive();
}

void MainWindow::sendNextSearchFrame()
{
    if (m_currentSearchId > m_searchEndId) {
        // 查找完成
        m_searchTimer->stop();
        ui->SearchButton->setText("查找设备");
        return;
    }

    quint32 id = m_currentSearchId;

    if (m_pcanManager->sendMessage(id, m_searchData)) {
        QString time = QDateTime::currentDateTime().toString("hh:mm:ss.zzz");

        m_txCount++;
        updateCounters();

    } else {
        PrintLog(QString("[错误] ID: 0x%1 发送失败").arg(id, 0, 16));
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
    for (quint8 id = 3; id <= 6; id++)
    {
        enqueueMessage(id, data);
    }
    //QThread::msleep(100);
    enqueueMessage(1, data);
    //qDebug() << "data:" << data;    //QTimer::singleShot(5, this, &MainWindow::on_btnGetData_clicked);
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
        enqueueMessage(id, data);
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
    enqueueMessage(2, data);
    QThread::msleep(300);
    for (quint8 id = 1; id <= 6; id++)
    {
        if(id == 2)
            continue;
        enqueueMessage(id, data);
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

if(ui->leftHandCheckBox->isChecked())
{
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
    //qDebug() << "Data:" << data.toHex().toUpper();
    enqueueMessage(2, data);
}
else if(ui->rightHandCheckBox->isChecked())
{
    for(quint8 id=1;id<3;id++)
    {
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
        //qDebug() << "Data:" << data.toHex().toUpper();
        enqueueMessage(id, data);
        QThread::msleep(1000);
    }
}

}

void MainWindow::on_btnGetData_clicked()
{
    on_btnGetTrabel_clicked();
    QThread::msleep(100);
    QByteArray data;
    //获取状态
    data.append(0xA0);
    for (quint8 id = 1; id <= 6; id++)
    {
        if(id == 2)
            continue;
        enqueueMessage(id, data);
    }

    //QTimer::singleShot(1500, this, &MainWindow::on_btnRestoration_clicked);
}

//读取行程
void MainWindow::on_btnGetTrabel_clicked()
{
    QByteArray data;
    //cmd
    data.append(0xAB);
    for (quint8 id = 1; id <= 6; id++)
    {
        enqueueMessage(id, data);
    }

    data[0] = 0xAE;
    for (quint8 id = 1; id <= 6; id++)
    {
        enqueueMessage(id, data);
    }

    data[0] = 0xB0;
    for (quint8 id = 1; id <= 6; id++)
    {
        enqueueMessage(id, data);
    }

    //QThread::msleep(100);//100ms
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

QString selectColor(Travel mode,uint32_t real, uint32_t exp)
{
    QColor initialColor = Qt::black;//默认黑色
    switch (mode)
    {
     case Travel::TravelS:
        {
            if(real != exp)
            {
                initialColor = Qt::red;
            }
        }
    break;
     case Travel::TravelL:
        {
            if(real > exp)
            {
                initialColor = Qt::red;
            }
        }
    break;
    default:
        initialColor = Qt::black;
    break;
    }
    QString style = QString("color: %1;").arg(initialColor.name());
    return style;
}

void MainWindow::TravelDataWrit()
{
    QString style = "color: black;";
    if(ui->checkBox_ant->isChecked())
    {
        ui->edit_maxTravel1->setText(QString::number(travel_ant[0].H_real));
        ui->edit_maxTravel2->setText(QString::number(travel_ant[1].H_real));
        ui->edit_maxTravel3->setText(QString::number(travel_ant[2].H_real));
        ui->edit_maxTravel4->setText(QString::number(travel_ant[3].H_real));
        ui->edit_maxTravel5->setText(QString::number(travel_ant[4].H_real));
        ui->edit_maxTravel6->setText(QString::number(travel_ant[5].H_real));

        style = selectColor(Travel::TravelS,travel_ant[0].S_real,travel_ant[0].S_exp);
        ui->edit_Travel1->setStyleSheet(style);
        ui->edit_Travel1->setText(QString::number(travel_ant[0].S_real));

        style = selectColor(Travel::TravelS,travel_ant[1].S_real,travel_ant[1].S_exp);
        ui->edit_Travel2->setStyleSheet(style);
        ui->edit_Travel2->setText(QString::number(travel_ant[1].S_real));

        style = selectColor(Travel::TravelS,travel_ant[2].S_real,travel_ant[2].S_exp);
        ui->edit_Travel3->setStyleSheet(style);
        ui->edit_Travel3->setText(QString::number(travel_ant[2].S_real));

        style = selectColor(Travel::TravelS,travel_ant[3].S_real,travel_ant[3].S_exp);
        ui->edit_Travel4->setStyleSheet(style);
        ui->edit_Travel4->setText(QString::number(travel_ant[3].S_real));

        style = selectColor(Travel::TravelS,travel_ant[4].S_real,travel_ant[4].S_exp);
        ui->edit_Travel5->setStyleSheet(style);
        ui->edit_Travel5->setText(QString::number(travel_ant[4].S_real));

        style = selectColor(Travel::TravelS,travel_ant[5].S_real,travel_ant[5].S_exp);
        ui->edit_Travel6->setStyleSheet(style);
        ui->edit_Travel6->setText(QString::number(travel_ant[5].S_real));

        style = selectColor(Travel::TravelL,travel_ant[0].L_real,100);
        ui->edit_minTravel1->setStyleSheet(style);
        ui->edit_minTravel1->setText(QString::number(travel_ant[0].L_real));

        style = selectColor(Travel::TravelL,travel_ant[1].L_real,200);
        ui->edit_minTravel2->setStyleSheet(style);
        ui->edit_minTravel2->setText(QString::number(travel_ant[1].L_real));

        style = selectColor(Travel::TravelL,travel_ant[2].L_real,200);
        ui->edit_minTravel3->setStyleSheet(style);
        ui->edit_minTravel3->setText(QString::number(travel_ant[2].L_real));

        style = selectColor(Travel::TravelL,travel_ant[3].L_real,200);
        ui->edit_minTravel4->setStyleSheet(style);
        ui->edit_minTravel4->setText(QString::number(travel_ant[3].L_real));

        style = selectColor(Travel::TravelL,travel_ant[4].L_real,200);
        ui->edit_minTravel5->setStyleSheet(style);
        ui->edit_minTravel5->setText(QString::number(travel_ant[4].L_real));

        style = selectColor(Travel::TravelL,travel_ant[5].L_real,200);
        ui->edit_minTravel6->setStyleSheet(style);
        ui->edit_minTravel6->setText(QString::number(travel_ant[5].L_real));
    }
    else
    {
        switch (ui->Reduction_ratio_comboBox->currentIndex())
        {
            case 0:
                ui->edit_maxTravel1->setText(QString::number(travel[0].H_real));
                ui->edit_maxTravel2->setText(QString::number(travel[1].H_real));
                ui->edit_maxTravel3->setText(QString::number(travel[2].H_real));
                ui->edit_maxTravel4->setText(QString::number(travel[3].H_real));
                ui->edit_maxTravel5->setText(QString::number(travel[4].H_real));
                ui->edit_maxTravel6->setText(QString::number(travel[5].H_real));

                style = selectColor(Travel::TravelS,travel[0].S_real,travel[0].S_exp);
                ui->edit_Travel1->setStyleSheet(style);
                ui->edit_Travel1->setText(QString::number(travel[0].S_real));

                style = selectColor(Travel::TravelS,travel[1].S_real,travel[1].S_exp);
                ui->edit_Travel2->setStyleSheet(style);
                ui->edit_Travel2->setText(QString::number(travel[1].S_real));

                style = selectColor(Travel::TravelS,travel[2].S_real,travel[2].S_exp);
                ui->edit_Travel3->setStyleSheet(style);
                ui->edit_Travel3->setText(QString::number(travel[2].S_real));

                style = selectColor(Travel::TravelS,travel[3].S_real,travel[3].S_exp);
                ui->edit_Travel4->setStyleSheet(style);
                ui->edit_Travel4->setText(QString::number(travel[3].S_real));

                style = selectColor(Travel::TravelS,travel[4].S_real,travel[4].S_exp);
                ui->edit_Travel5->setStyleSheet(style);
                ui->edit_Travel5->setText(QString::number(travel[4].S_real));

                style = selectColor(Travel::TravelS,travel[5].S_real,travel[5].S_exp);
                ui->edit_Travel6->setStyleSheet(style);
                ui->edit_Travel6->setText(QString::number(travel[5].S_real));

                style = selectColor(Travel::TravelL,travel[0].L_real,100);
                ui->edit_minTravel1->setStyleSheet(style);
                ui->edit_minTravel1->setText(QString::number(travel[0].L_real));

                style = selectColor(Travel::TravelL,travel[1].L_real,200);
                ui->edit_minTravel2->setStyleSheet(style);
                ui->edit_minTravel2->setText(QString::number(travel[1].L_real));

                style = selectColor(Travel::TravelL,travel[2].L_real,200);
                ui->edit_minTravel3->setStyleSheet(style);
                ui->edit_minTravel3->setText(QString::number(travel[2].L_real));

                style = selectColor(Travel::TravelL,travel[3].L_real,200);
                ui->edit_minTravel4->setStyleSheet(style);
                ui->edit_minTravel4->setText(QString::number(travel[3].L_real));

                style = selectColor(Travel::TravelL,travel[4].L_real,200);
                ui->edit_minTravel5->setStyleSheet(style);
                ui->edit_minTravel5->setText(QString::number(travel[4].L_real));

                style = selectColor(Travel::TravelL,travel[5].L_real,200);
                ui->edit_minTravel6->setStyleSheet(style);
                ui->edit_minTravel6->setText(QString::number(travel[5].L_real));
                break;
            case 1:
                ui->edit_maxTravel1->setText(QString::number(travel2[0].H_real));
                ui->edit_maxTravel2->setText(QString::number(travel2[1].H_real));
                ui->edit_maxTravel3->setText(QString::number(travel2[2].H_real));
                ui->edit_maxTravel4->setText(QString::number(travel2[3].H_real));
                ui->edit_maxTravel5->setText(QString::number(travel2[4].H_real));
                ui->edit_maxTravel6->setText(QString::number(travel2[5].H_real));

                style = selectColor(Travel::TravelS,travel2[0].S_real,travel2[0].S_exp);
                ui->edit_Travel1->setStyleSheet(style);
                ui->edit_Travel1->setText(QString::number(travel2[0].S_real));

                style = selectColor(Travel::TravelS,travel2[1].S_real,travel2[1].S_exp);
                ui->edit_Travel2->setStyleSheet(style);
                ui->edit_Travel2->setText(QString::number(travel2[1].S_real));

                style = selectColor(Travel::TravelS,travel2[2].S_real,travel2[2].S_exp);
                ui->edit_Travel3->setStyleSheet(style);
                ui->edit_Travel3->setText(QString::number(travel2[2].S_real));

                style = selectColor(Travel::TravelS,travel2[3].S_real,travel2[3].S_exp);
                ui->edit_Travel4->setStyleSheet(style);
                ui->edit_Travel4->setText(QString::number(travel2[3].S_real));

                style = selectColor(Travel::TravelS,travel2[4].S_real,travel2[4].S_exp);
                ui->edit_Travel5->setStyleSheet(style);
                ui->edit_Travel5->setText(QString::number(travel2[4].S_real));

                style = selectColor(Travel::TravelS,travel2[5].S_real,travel2[5].S_exp);
                ui->edit_Travel6->setStyleSheet(style);
                ui->edit_Travel6->setText(QString::number(travel2[5].S_real));

                style = selectColor(Travel::TravelL,travel2[0].L_real,100);
                ui->edit_minTravel1->setStyleSheet(style);
                ui->edit_minTravel1->setText(QString::number(travel2[0].L_real));

                style = selectColor(Travel::TravelL,travel2[1].L_real,200);
                ui->edit_minTravel2->setStyleSheet(style);
                ui->edit_minTravel2->setText(QString::number(travel2[1].L_real));

                style = selectColor(Travel::TravelL,travel2[2].L_real,200);
                ui->edit_minTravel3->setStyleSheet(style);
                ui->edit_minTravel3->setText(QString::number(travel2[2].L_real));

                style = selectColor(Travel::TravelL,travel2[3].L_real,200);
                ui->edit_minTravel4->setStyleSheet(style);
                ui->edit_minTravel4->setText(QString::number(travel2[3].L_real));

                style = selectColor(Travel::TravelL,travel2[4].L_real,200);
                ui->edit_minTravel5->setStyleSheet(style);
                ui->edit_minTravel5->setText(QString::number(travel2[4].L_real));

                style = selectColor(Travel::TravelL,travel2[5].L_real,200);
                ui->edit_minTravel6->setStyleSheet(style);
                ui->edit_minTravel6->setText(QString::number(travel2[5].L_real));
                break;
            default:
                break;
        }

    }

}

void MainWindow::on_btnSetTrabel_clicked()
{
    if(ui->checkBox_ant->isChecked())
    {
        //设置下限
        for (quint8 i = 0; i <= 5; i++)
        {
            if(i == 1)
                continue;
            QByteArray data;
            data.append(0xB1);  // 命令字

            // 直接内存拷贝，保持原始字节顺序
            uint32_t value = travel_ant[i].L_exp;
            data.append(reinterpret_cast<const char*>(&value), sizeof(value));

            qDebug() << "travel_ant[" << i << "].L_exp =" << travel_ant[i].L_exp;
            enqueueMessage(i + 1, data);
            qDebug() << "send:" << data.toHex();
            QThread::msleep(2);
        }

        QThread::msleep(10);//100ms
        //设置行程
        for (quint8 i = 0; i <= 5; i++)
        {
            if(i == 1)
                continue;
            QByteArray data;
            data.append(0xAC);  // 命令字

            // 直接内存拷贝，保持原始字节顺序
            uint32_t value = travel_ant[i].S_exp;
            data.append(reinterpret_cast<const char*>(&value), sizeof(value));

            qDebug() << "travel_ant[" << i << "].S_exp =" << travel_ant[i].S_exp;
            enqueueMessage(i + 1, data);
            qDebug() << "send:" << data.toHex();
            QThread::msleep(2);
        }
    }
    else
    {
        switch (ui->Reduction_ratio_comboBox->currentIndex())
        {
            case 0:
                for (quint8 i = 0; i <= 5; i++)
                {
                    if(i == 1)
                        continue;
                    QByteArray data;
                    data.append(0xB1);  // 命令字

                    // 直接内存拷贝，保持原始字节顺序
                    uint32_t value = travel[i].L_exp;
                    data.append(reinterpret_cast<const char*>(&value), sizeof(value));

                    qDebug() << "travel[" << i << "].L_exp =" << travel[i].L_exp;
                    enqueueMessage(i + 1, data);
                    qDebug() << "send:" << data.toHex();
                    QThread::msleep(2);
                }

                QThread::msleep(10);//100ms

                for (quint8 i = 0; i <= 5; i++)
                {
                    if(i == 1)
                        continue;
                    QByteArray data;
                    data.append(0xAC);  // 命令字

                    // 直接内存拷贝，保持原始字节顺序
                    uint32_t value = travel[i].S_exp;
                    data.append(reinterpret_cast<const char*>(&value), sizeof(value));

                    qDebug() << "travel[" << i << "].S_exp =" << travel[i].S_exp;
                    enqueueMessage(i + 1, data);
                    qDebug() << "send:" << data.toHex();
                    QThread::msleep(2);
                }
                break;
            case 1:
                for (quint8 i = 0; i <= 5; i++)
                {
                    if(i == 1)
                        continue;
                    QByteArray data;
                    data.append(0xB1);  // 命令字

                    // 直接内存拷贝，保持原始字节顺序
                    uint32_t value = travel2[i].L_exp;
                    data.append(reinterpret_cast<const char*>(&value), sizeof(value));

                    qDebug() << "travel[" << i << "].L_exp =" << travel2[i].L_exp;
                    enqueueMessage(i + 1, data);
                    qDebug() << "send:" << data.toHex();
                    QThread::msleep(2);
                }

                QThread::msleep(10);//100ms

                for (quint8 i = 0; i <= 5; i++)
                {
                    if(i == 1)
                        continue;
                    QByteArray data;
                    data.append(0xAC);  // 命令字

                    // 直接内存拷贝，保持原始字节顺序
                    uint32_t value = travel2[i].S_exp;
                    data.append(reinterpret_cast<const char*>(&value), sizeof(value));

                    qDebug() << "travel[" << i << "].S_exp =" << travel2[i].S_exp;
                    enqueueMessage(i + 1, data);
                    qDebug() << "send:" << data.toHex();
                    QThread::msleep(2);
                }
                break;
            default:
                break;
        }

    }

}

void MainWindow::setLow()
{
    QByteArray data;
    data.append(0xB9);
    for (quint8 i = 1; i <= 6; i++)
    {
        enqueueMessage(i, data);
    }
}
void MainWindow::on_btnBack_clicked()
{
    int16_t back_diff = 0;
    QString message;
    for (quint8 id = 1; id <= 6; id++)
    {
        if(id == 2)
            continue;
        QByteArray data;
        //cmd
        data.append(0xAA);

        if(ui->checkBox_ant->isChecked())
        {
            //位置
            back_diff = travel_ant[id-1].P_real - travel_ant[id-1].P_exp;
        }
        else
        {
            switch (ui->Reduction_ratio_comboBox->currentIndex())
            {
                case 0:
                    back_diff = travel[id-1].P_real - travel[id-1].P_exp;
                    break;
                case 1:
                    back_diff = travel2[id-1].P_real - travel2[id-1].P_exp;
                    break;
                default:
                    break;
            }
        }
        if(ui->rubberCheckBox->isChecked() && id != 1)
        {
            back_diff += 400;
        }
        if(back_diff < 0)
            back_diff = 0;
        message += QString("[%1] 电机位置： %2\n")
                         .arg(QDateTime::currentDateTime().toString("hh:mm:ss"))
                         .arg(QString::number(back_diff));
        data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));

        //速度
        data.append(0xD0);
        data.append(0x07);
        //电流
        data.append(0x08);
        data.append(0x3E);

        enqueueMessage(id, data);
        qDebug() << "back_diff:" << back_diff<< "P_real:" << travel_ant[id-1].P_real<< "P_exp:" << travel_ant[id-1].P_exp;
    }
    PrintLog(message);
}

void MainWindow::on_btnSetLow_clicked()
{
    //设置下限
    QByteArray data;
    data.append(0xB9);
    for (quint8 i = 1; i <= 6; i++)
    {
        if(i == 2)
            continue;
        enqueueMessage(i, data);
        qDebug() << "send:" << data.toHex();
    }

    QThread::msleep(300);//100ms

    //设置行程
    for (quint8 i = 0; i <= 5; i++)
    {
        if(i == 1)
            continue;
        QByteArray data;
        data.append(0xAC);  // 命令字

        uint32_t value;
        if(ui->checkBox_ant->isChecked())
        {
            value = travel_ant[i].S_exp;
        }
        else
        {
            switch (ui->Reduction_ratio_comboBox->currentIndex())
            {
                case 0:
                    value = travel[i].S_exp;
                    break;
                case 1:
                    value = travel2[i].S_exp;
                    break;
                default:
                    break;
            }
        }

        data.append(reinterpret_cast<const char*>(&value), sizeof(value));

        enqueueMessage(i + 1, data);
        qDebug() << "send:" << data.toHex();
    }
}


void MainWindow::on_btnGetData_1_clicked()
{
    on_btnGetTrabel_clicked();
    QThread::msleep(100);
    QByteArray data;
    //cmd
    data.append(0xA0);
    enqueueMessage(2, data);
}

void MainWindow::on_btnBack_1_clicked()
{
    int16_t back_diff = 0;
    QString message;
    if(ui->leftHandCheckBox->isChecked())
    {
        // 打印结果
        //qDebug() << "Data:" << data.toHex().toUpper();
        for(int id = 2;id > 0;id--)
        {
            QByteArray data;
            //cmd
            data.append(0xAA);

            //位置
            if(id == 2)
            {
                if(ui->checkBox_ant->isChecked())
                {
                    back_diff = travel_ant[1].P_real - travel_ant[1].P_exp;
                }
                else
                {
                    switch (ui->Reduction_ratio_comboBox->currentIndex())
                    {
                        case 0:
                            back_diff = travel[1].P_real - travel[1].P_exp;
                            break;
                        case 1:
                            back_diff = travel2[1].P_real - travel2[1].P_exp;
                            break;
                        default:
                            break;
                    }
                }
                if(ui->rubberCheckBox->isChecked())
                {
                    back_diff += 400;
                }
                if(back_diff < 0)
                    back_diff = 0;
                message += QString("[%1] 电机位置： %2\n")
                                 .arg(QDateTime::currentDateTime().toString("hh:mm:ss"))
                                 .arg(QString::number(back_diff));
                data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));
            }
            else
            {
                //位置
                back_diff = 0x00;
                data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));
            }
            //速度
            data.append(0xD0);
            data.append(0x07);
            //电流
            data.append(0x08);
            data.append(0x3E);

            enqueueMessage(id, data);
            //QThread::msleep(1000);
        }
    }
    else if(ui->rightHandCheckBox->isChecked())
    {
        // 打印结果
        //qDebug() << "Data:" << data.toHex().toUpper();
        for(int id = 2;id > 0;id--)
        {
            QByteArray data;
            //cmd
            data.append(0xAA);

            //位置
            if(id == 2)
            {
                if(ui->checkBox_ant->isChecked())
                {
                    back_diff = travel_ant[1].P_real - 1300;
                }
                else
                {
                    switch (ui->Reduction_ratio_comboBox->currentIndex())
                    {
                        case 0:
                            back_diff = travel[1].P_real - 1300;
                            break;
                        case 1:
                            back_diff = travel2[1].P_real - 1300;
                            break;
                        default:
                            break;
                    }
                }
                if(ui->rubberCheckBox->isChecked())
                {
                    back_diff += 400;
                }
                if(back_diff < 0)
                    back_diff = 0;
                message += QString("[%1] 电机位置： %2\n")
                                 .arg(QDateTime::currentDateTime().toString("hh:mm:ss"))
                                 .arg(QString::number(back_diff));
                data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));
                qDebug() << "back_diff:" << back_diff<< "P_real:" << travel_ant[1].P_real<< "P_exp:1300";
            }
            else
            {
                //位置
                back_diff = 0x00;
                data.append(reinterpret_cast<const char*>(&back_diff), sizeof(back_diff));
            }
            //速度
            data.append(0xD0);
            data.append(0x07);
            //电流
            data.append(0x08);
            data.append(0x3E);

            enqueueMessage(id, data);
            QThread::msleep(1000);
        }
    }
    PrintLog(message);
}

void MainWindow::on_btnSetLow_1_clicked()
{
    //设置下限
    QByteArray data;
    data.append(0xB9);
    enqueueMessage(2, data);


    QThread::msleep(100);//100ms

    //设置行程
    data.clear();
    data.append(0xAC);  // 命令字

    uint32_t value;
    if(ui->checkBox_ant->isChecked())
    {
        value = travel_ant[1].S_exp;
    }
    else
    {
        switch (ui->Reduction_ratio_comboBox->currentIndex())
        {
            case 0:
                value = travel[1].S_exp;
                break;
            case 1:
                value = travel2[1].S_exp;
                break;
            default:
                break;
        }
    }
    data.append(reinterpret_cast<const char*>(&value), sizeof(value));
    enqueueMessage(2, data);
    qDebug() << "send:" << data.toHex();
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
    double curValue = 0;
    if (response.functionCode != MODBUS_READ_HOLDING_REGISTERS) {
            return;
        }

        // 检查是否是12通道数据格式
        if (response.data.length() != 48) {
            qDebug() << " 不是12通道数据，数据长度:" << response.data.length();
            return;
        }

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
                status = " 无效数据";
                valueStr = "N/A";
            } else if (unsignedValue == SPECIAL_STATUS) {
                status = "特殊状态";
                valueStr = "SPECIAL";
            } else {
                status = "正常数据";
                curValue = (value / 10.0) * 9.80665;
                valueStr = QString::number(curValue);
                BSQJNData[channel] = curValue;
            }

            analysis += QString("  通道%1: %2 %3\n")
                       .arg(channel + 1, 2)
                       .arg(valueStr)
                       //.arg(unsignedValue, 8, 16, QLatin1Char('0'))
                       .arg(status);

//            qDebug() << "压力通道" << channel << " 原始值：" << value << "-：" << status;
//            qDebug() << "压力通道" << channel << " 当前值：" << curValue << "-：" << status;
            // 更新UI显示
            updatePressureDisplay(channel + 1, curValue, status);
        }

        //appendLog(analysis);

        // 在状态栏显示
        //statusBar()->showMessage(QString("12通道压力数据已更新"), 3000);
}

void MainWindow::updatePressureDisplay(int channel, double value, const QString &status)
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
    //qDebug() << "压力通道" << channel << ":" << value << "-" << status;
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
    //QString logMessage;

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

//    ui->logTextEdit->append(logMessage);

//    // 自动滚动到底部
//    QScrollBar *scrollbar = ui->logTextEdit->verticalScrollBar();
//    scrollbar->setValue(scrollbar->maximum());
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

    // 检查是否有未完成的请求
    if (m_modbus->isRequestInProgress()) {
        appendLog("错误: 上一个请求尚未完成", true);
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
        appendLog("压力数据请求发送失败", true);
    }
}

// 开始定时发送
void MainWindow::startTimerFdata()
{
    m_FdataTimer->setInterval(100);

    m_FdataTimer->start();
}

// 停止定时发送
void MainWindow::stopTimerFdata()
{
    m_FdataTimer->stop();
}

// 定时发送数据
void MainWindow::sendTimerFData()
{
    //设置主动上报
    QByteArray data;
    data.append(0xB6);
    uint16_t value = 0x00;
    data.append(reinterpret_cast<const char*>(&value), sizeof(value));
    for (quint8 i = 1; i <= 6; i++)
    {
        enqueueMessage(i, data);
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
        // 更新UI
        ui->btnGetBSQJNData->setText("停止");
        ui->btnGetBSQJNData->setStyleSheet("background-color: rgb(255, 0, 0); color: white;");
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
//    //设置主动上报
//    QByteArray data;
//    data.append(0xEE);
//    uint16_t value = 0xC8;
//    data.append(reinterpret_cast<const char*>(&value), sizeof(value));
//    for (quint8 i = 1; i <= 6; i++)
//    {
//        enqueueMessage(i, data);
//    }
    startTimerFdata();

}


void MainWindow::on_tab2Executebtn_clicked()
{
    // 验证CAN ID
    bool ok;
    quint32 id = ui->editCanId->text().toUInt(&ok, 16);
    if (!ok || id > 0x7FF) {
        QMessageBox::warning(this, "输入错误", "CAN ID必须是0-0x7FF之间的16进制数");
        ui->editCanId->setFocus();
        return;
    }
    // 获取电流
    int electricity_num = ui->tab2EleEdit->text().toInt();

    // 将32位的currentTextHex分解为两个16位的数据
    quint8 elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
    quint8 elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节

    QByteArray data;
    //cmd
    data.append(0xaa);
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
    enqueueMessage(id, data);
}

void MainWindow::on_tab2Resetbtn_clicked()
{
    // 验证CAN ID
    bool ok;
    quint32 id = ui->editCanId->text().toUInt(&ok, 16);
    if (!ok || id > 0x7FF) {
        QMessageBox::warning(this, "输入错误", "CAN ID必须是0-0x7FF之间的16进制数");
        ui->editCanId->setFocus();
        return;
    }
    // 获取电流
    int electricity_num = ui->tab2EleEdit->text().toInt();

    // 将32位的currentTextHex分解为两个16位的数据
    quint8 elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
    quint8 elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节

    QByteArray data;
    //cmd
    data.append(0xaa);
    //位置
    data.append(static_cast<char>(0x00));
    data.append(static_cast<char>(0x00));
    //速度
    data.append(0xD0);
    data.append(0x07);
    //电流
    data.append(elenum_lowByte);
    data.append(elenum_highByte);

    // 打印结果
    enqueueMessage(id, data);
}

void MainWindow::on_stopRepotFeelingrbtn_clicked()
{
//    //设置主动上报
//    QByteArray data;
//    data.append(0xEE);
//    uint16_t value = 0x00;
//    data.append(reinterpret_cast<const char*>(&value), sizeof(value));
//    for (quint8 i = 1; i <= 6; i++)
//    {
//        enqueueMessage(i, data);
//    }
    stopTimerFdata();
}

void MainWindow::on_btnSetTrabel1_clicked()
{
    QByteArray data;
    data.append(0xB1);  // 命令字

    // 直接内存拷贝，保持原始字节顺序
    uint32_t value = travel_ant[1].L_exp;
    data.append(reinterpret_cast<const char*>(&value), sizeof(value));

    qDebug() << "travel_ant[" << 1 << "].L_exp =" << travel_ant[1].L_exp;
    enqueueMessage(2, data);
    qDebug() << "send:" << data.toHex();

    QThread::msleep(100);//100ms

    data.clear();
    data.append(0xAC);  // 命令字

    if(ui->checkBox_ant->isChecked())
    {
        value = travel_ant[1].S_exp;
    }
    else
    {
        switch (ui->Reduction_ratio_comboBox->currentIndex())
        {
            case 0:
                value = travel[1].S_exp;
                break;
            case 1:
                value = travel2[1].S_exp;
                break;
            default:
                break;
        }
    }

    data.append(reinterpret_cast<const char*>(&value), sizeof(value));

    enqueueMessage(2, data);
    qDebug() << "send:" << data.toHex();
}

QString getDateTimeComponents() {
    QDateTime currentDateTime = QDateTime::currentDateTime();

    // 获取年月日
    int year = currentDateTime.date().year();
    int month = currentDateTime.date().month();
    int day = currentDateTime.date().day();

    // 获取时分秒
    int hour = currentDateTime.time().hour();
    int minute = currentDateTime.time().minute();
    int second = currentDateTime.time().second();

    // 格式化为字符串
    QString dateTimeStr = QString("%1-%2-%3  %4:%5:%6")
                         .arg(year).arg(month).arg(day)
                         .arg(hour).arg(minute).arg(second);
    qDebug() << "完整时间:" << dateTimeStr;
    return dateTimeStr;
}

bool MainWindow::exportTravelArrayWithDialog(Travel_t travel[], QWidget *parent)
{
    QString defaultFileName = SN + "_出厂参数.csv";
    QString filename = QFileDialog::getSaveFileName(
        parent,
        "选择保存路径",
        defaultFileName,
        "CSV文件 (*.csv);;文本文件 (*.txt);;所有文件 (*.*)"
    );

    if (filename.isEmpty()) {
        return false;
    }

    QFile file(filename);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::critical(parent, "错误", "无法创建文件: " + filename);
        return false;
    }

    QTextStream out(&file);
    // Qt5 使用 setCodec
    out.setCodec("UTF-8");

    // 写入BOM
    out.setGenerateByteOrderMark(true);
    out<<"Time:"<<getDateTimeComponents()<<"\n";

    out << "Versions:"<<Versions<< "\n";
    out << "SN:"<<SN<< "\n";

    out << "ID,Trip min,Trip value,Trip max\n";

    for (int i = 0; i < 6; i++) {
        out << "ID" << i << ": "
            << travel[i].L_real << ",  "
            << travel[i].S_real << ",  "
            << travel[i].H_real << "\n";
    }

    file.close();

    QMessageBox::information(parent, "成功", QString("数据已成功导出到:\n%1").arg(filename));
    return true;
}

void MainWindow::getSN(int ID)
{
    SN.clear();
    for (quint8 id = 0; id <= 4; id++)
    {
        QByteArray data;
        //cmd
        data.append(0xE6);
        data.append(id);
        enqueueMessage(ID, data);
    }
}

void MainWindow::setSN(int ID)
{
    SN.clear();
    for (quint8 id = 0; id <= 4; id++)
    {
        QByteArray data;
        //cmd
        data.append(0xE6);
        data.append(id);
        enqueueMessage(ID, data);
    }
}

void MainWindow::getVersions(int ID)
{
    Versions.clear();
    QByteArray data;
    //cmd
    data.append(0xF0);
    enqueueMessage(ID, data);
}

void MainWindow::on_btnSaveConfig_clicked()
{
    on_btnGetTrabel_clicked();
    QThread::msleep(100);
    getSN(1);
    QThread::msleep(100);
    getVersions(1);
    //QThread::msleep(2000);
    QTimer::singleShot(2000, this, [this]() {
        exportTravelArrayWithDialog(travel);  // 传递参数
    });
    //exportTravelArrayWithDialog(travel);
}

static QVector<double> solveLinearSystem(QVector<QVector<double>> A, QVector<double> b) {
    int n = A.size();

    // 列主元高斯消元
    for (int i = 0; i < n; i++) {
        // 寻找列主元
        int maxRow = i;
        for (int k = i + 1; k < n; k++) {
            if (std::abs(A[k][i]) > std::abs(A[maxRow][i])) {
                maxRow = k;
            }
        }

        // 交换行
        if (maxRow != i) {
            for (int k = i; k < n; k++) {
                std::swap(A[i][k], A[maxRow][k]);
            }
            std::swap(b[i], b[maxRow]);
        }

        // 奇异矩阵检查
        if (std::abs(A[i][i]) < 1e-15) {
            qDebug() << "警告：矩阵接近奇异";
            continue;
        }

        // 消元
        for (int k = i + 1; k < n; k++) {
            double factor = A[k][i] / A[i][i];
            for (int j = i; j < n; j++) {
                A[k][j] -= factor * A[i][j];
            }
            b[k] -= factor * b[i];
        }
    }

    // 回代求解
    QVector<double> x(n, 0.0);
    for (int i = n - 1; i >= 0; i--) {
        x[i] = b[i];
        for (int j = i + 1; j < n; j++) {
            x[i] -= A[i][j] * x[j];
        }
        x[i] /= A[i][i];
    }

    return x;
}

// 浮点数转IEEE754十六进制
QString floatToHex(float value) {
    union {
        float f;
        uint32_t i;
    } converter;

    converter.f = value;

    // 小端序字节
    QByteArray bytes;
    bytes.append(static_cast<char>((converter.i) & 0xFF));
    bytes.append(static_cast<char>((converter.i >> 8) & 0xFF));
    bytes.append(static_cast<char>((converter.i >> 16) & 0xFF));
    bytes.append(static_cast<char>((converter.i >> 24) & 0xFF));

    return bytes.toHex().toUpper();
}

static QVector<double> polyfit(const QVector<double> &x, const QVector<double> &y, int degree) {
    int n = x.size();
    int m = degree + 1;

    if (n <= degree) {
        qDebug() << "错误：数据点数量不足以进行" << degree << "次多项式拟合";
        return QVector<double>();
    }

    // 构建范德蒙德矩阵
    QVector<QVector<double>> V(n, QVector<double>(m, 1.0));
    for (int i = 0; i < n; i++) {
        for (int j = 1; j < m; j++) {
            V[i][j] = V[i][j-1] * x[i];
        }
    }

    // 构建正规方程: V^T * V * coefficients = V^T * y
    QVector<QVector<double>> VtV(m, QVector<double>(m, 0.0));
    QVector<double> Vty(m, 0.0);

    for (int i = 0; i < m; i++) {
        for (int j = 0; j < m; j++) {
            double sum = 0.0;
            for (int k = 0; k < n; k++) {
                sum += V[k][i] * V[k][j];
            }
            VtV[i][j] = sum;
        }

        double sum = 0.0;
        for (int k = 0; k < n; k++) {
            sum += V[k][i] * y[k];
        }
        Vty[i] = sum;
    }

    // 使用列主元高斯消元法求解
    QVector<double> coeff = solveLinearSystem(VtV, Vty);

    // 关键修正：反转系数顺序以匹配Python的np.polyfit
    std::reverse(coeff.begin(), coeff.end());

    return coeff;
}

static double polyval(const QVector<double> &coefficients, double x) {
    double result = 0.0;
    int n = coefficients.size();

    // 霍纳法则计算多项式值 - 系数顺序为 [x³, x², x, 常数]
    for (int i = 0; i < n; i++) {
        result = result * x + coefficients[i];
    }

    return result;
}

//void MainWindow::getPolyfitData()
//{
//    clearFvalData();

//    int electricity_num = 0;
//    quint8 elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
//    quint8 elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节
////    quint8 elenum_lowByte = 0x00;  // 最低字节
////    quint8 elenum_highByte = 0x96; //150 次低字节
//    QByteArray data;
//    //cmd
//    data.append(0xAA);
//    //位置
//    data.append(0xFF);
//    data.append(0x0F);
//    //速度
//    data.append(0xD0);
//    data.append(0x07);
//    //电流
//    data.append(elenum_lowByte);
//    data.append(elenum_highByte);
//    for(int i = 0;i < 8;i++)
//    {
//        data[1] = 0xFF;
//        data[2] = 0x0F;
//        electricity_num += 150;
//        elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
//        elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节
//        data[5] = elenum_lowByte;
//        data[6] = elenum_highByte;

//        qDebug() << "Data:" << data.toHex().toUpper();
//        for (quint8 id = 2; id <= 6; id++)
//        {
//            enqueueMessage(id, data);
//        }
//        QThread::msleep(2000);
//        updataFvalData();
//        data[1] = 0x00;
//        data[2] = 0x00;
//        for (quint8 id = 2; id <= 6; id++)
//        {
//            enqueueMessage(id, data);
//        }
//        QThread::msleep(1000);
//    }
//    printFvalData();
//}

void MainWindow::getPolyfitData()
{
    // 验证CAN ID
    bool ok;
    quint32 id = ui->editCanId->text().toUInt(&ok, 16);
    if (!ok || id > 0x7FF) {
        QMessageBox::warning(this, "输入错误", "CAN ID必须是0-0x7FF之间的16进制数");
        ui->editCanId->setFocus();
        return;
    }

    // 获取电流
    int electricity_num = ui->tab2EleEdit->text().toInt();

    // 将32位的currentTextHex分解为两个16位的数据
    quint8 elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
    quint8 elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节

    QByteArray data;
    //cmd
    data.append(0xAA);
    if(executeCount % 2 != 0)
    {
        int electricity = 2000;
        //位置
        data.append(static_cast<char>(0x00));
        data.append(static_cast<char>(0x00));
        //速度
        data.append(0xD0);
        data.append(0x07);

        elenum_lowByte = static_cast<quint8>(electricity & 0xFF);         // 最低字节
        elenum_highByte = static_cast<quint8>((electricity >> 8) & 0xFF); // 次低字节
        //电流
        data[5] = elenum_lowByte;
        data[6] = elenum_highByte;
        updataFvalData();
    }
    else
    { 
        //位置
        data.append(0xFF);
        data.append(0x0F);
        //速度
        data.append(0xD0);
        data.append(0x07);


        int electricity_addnum = ui->EleAddEdit->text().toInt();
        electricity_num += (executeCount/2) * electricity_addnum;
        elenum_lowByte = static_cast<quint8>(electricity_num & 0xFF);         // 最低字节
        elenum_highByte = static_cast<quint8>((electricity_num >> 8) & 0xFF); // 次低字节
        //电流
        data[5] = elenum_lowByte;
        data[6] = elenum_highByte;
    }

    qDebug() << "Data:" << data.toHex().toUpper();
    enqueueMessage(id, data);
}

void MainWindow::onFTimerTimeout()
{
    executeCount++;

    // 执行你的函数
    getPolyfitData();

    qDebug() << "已执行次数:" << executeCount;
    bool ok;
    quint32 id = ui->editCanId->text().toUInt(&ok, 16);
    if (!ok || id > 0x7FF) {
        QMessageBox::warning(this, "输入错误", "CAN ID必须是0-0x7FF之间的16进制数");
        ui->editCanId->setFocus();
        return;
    }
    QStringList strListadc;
    QStringList strListfval;


    if (executeCount >= timerMaxCount) {

        if(id == 2)
        {
            for (double val : fval1) {
                strListfval << QString::number(val, 'f', 0); // 'f', 2 表示保留两位小数
            }
            for (double val : adc1) {
                strListadc << QString::number(val, 'f', 4); // 'f', 2 表示保留两位小数
            }
            PrintLog2("adc1 内容: " + strListadc.join(", "));
            PrintLog2("fval1 内容: " + strListfval.join(", "));
        }
        else if(id == 3)
        {
            for (double val : fval2) {
                strListfval << QString::number(val, 'f', 0); // 'f', 2 表示保留两位小数
            }
            for (double val : adc2) {
                strListadc << QString::number(val, 'f', 4); // 'f', 2 表示保留两位小数
            }
            PrintLog2("adc2 内容: " + strListadc.join(", "));
            PrintLog2("fval2 内容: " + strListfval.join(", "));
        }
        else if(id == 4)
        {
            for (double val : fval3) {
                strListfval << QString::number(val, 'f', 0); // 'f', 2 表示保留两位小数
            }
            for (double val : adc3) {
                strListadc << QString::number(val, 'f', 4); // 'f', 2 表示保留两位小数
            }
            PrintLog2("adc3 内容: " + strListadc.join(", "));
            PrintLog2("fval3 内容: " + strListfval.join(", "));
        }
        else if(id == 5)
        {
            for (double val : fval4) {
                strListfval << QString::number(val, 'f', 0); // 'f', 2 表示保留两位小数
            }
            for (double val : adc4) {
                strListadc << QString::number(val, 'f', 4); // 'f', 2 表示保留两位小数
            }
            PrintLog2("adc4 内容: " + strListadc.join(", "));
            PrintLog2("fval4 内容: " + strListfval.join(", "));
        }
        else if(id == 6)
        {
            for (double val : fval5) {
                strListfval << QString::number(val, 'f', 0); // 'f', 2 表示保留两位小数
            }
            for (double val : adc5) {
                strListadc << QString::number(val, 'f', 4); // 'f', 2 表示保留两位小数
            }
            PrintLog2("adc5 内容: " + strListadc.join(", "));
            PrintLog2("fval5 内容: " + strListfval.join(", "));
        }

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
        enqueueMessage(2, data);
        QThread::msleep(300);
        for (quint8 id = 1; id <= 6; id++)
        {
            if(id == 2)
                continue;
            enqueueMessage(id, data);
        }
        F_timer->stop();
        qDebug() << "定时执行完成，共执行" << timerMaxCount << "次";
        // 可选：删除计时器
//        F_timer->deleteLater();
    }
}

void MainWindow::showCoefficientData(int id)
{
    if((id == 0)||(id == 1)||(id == 2))
    {
        ui->coeffEdit11->setText(QString::number(Coefficient.coefficient1[3]));
        ui->coeffEdit12->setText(QString::number(Coefficient.coefficient1[2]));
        ui->coeffEdit13->setText(QString::number(Coefficient.coefficient1[1]));
        ui->coeffEdit14->setText(QString::number(Coefficient.coefficient1[0]));
    }
    if((id == 0)||(id == 3))
    {
        ui->coeffEdit21->setText(QString::number(Coefficient.coefficient2[3]));
        ui->coeffEdit22->setText(QString::number(Coefficient.coefficient2[2]));
        ui->coeffEdit23->setText(QString::number(Coefficient.coefficient2[1]));
        ui->coeffEdit24->setText(QString::number(Coefficient.coefficient2[0]));
    }

    if((id == 0)||(id == 4))
    {
        ui->coeffEdit31->setText(QString::number(Coefficient.coefficient3[3]));
        ui->coeffEdit32->setText(QString::number(Coefficient.coefficient3[2]));
        ui->coeffEdit33->setText(QString::number(Coefficient.coefficient3[1]));
        ui->coeffEdit34->setText(QString::number(Coefficient.coefficient3[0]));
    }

    if((id == 0)||(id == 5))
    {
        ui->coeffEdit41->setText(QString::number(Coefficient.coefficient4[3]));
        ui->coeffEdit42->setText(QString::number(Coefficient.coefficient4[2]));
        ui->coeffEdit43->setText(QString::number(Coefficient.coefficient4[1]));
        ui->coeffEdit44->setText(QString::number(Coefficient.coefficient4[0]));
    }

    if((id == 0)||(id == 6))
    {
        ui->coeffEdit51->setText(QString::number(Coefficient.coefficient5[3]));
        ui->coeffEdit52->setText(QString::number(Coefficient.coefficient5[2]));
        ui->coeffEdit53->setText(QString::number(Coefficient.coefficient5[1]));
        ui->coeffEdit54->setText(QString::number(Coefficient.coefficient5[0]));
    }
}

void MainWindow::assignmentCoefficientData(int id,int index,float data)
{
    if((id == 1) || (id == 2))
    {
        Coefficient.coefficient1[index] = data;
    }
    else if(id == 3)
    {
        Coefficient.coefficient2[index] = data;
    }
    else if(id == 4)
    {
        Coefficient.coefficient3[index] = data;
    }
    else if(id == 5)
    {
        Coefficient.coefficient4[index] = data;
    }
    else if(id == 6)
    {
        Coefficient.coefficient5[index] = data;
    }
}

void MainWindow::on_executebtn_clicked()
{
    clearCoefficientData();
    printFvalData();
    arrayOffval<<fval1<<fval2<<fval3<<fval4<<fval5;
    arrayOfadc<<adc1<<adc2<<adc3<<adc4<<adc5;
    int degree = 3;

    for(int id = 0;id < 5;id++)
    {
        // 多项式拟合
        QVector<double> coefficients = polyfit(arrayOffval[id] , arrayOfadc[id] , degree);
        qDebug() << "arrayOfadc[" << id << "]: " << arrayOfadc[id]<<"arrayOffval[" << id << "]: " << arrayOffval[id];
        if (coefficients.isEmpty()) {
            qDebug() << "多项式拟合失败!";
        }

        //设定标定触觉系数
        for (int i = 0; i < coefficients.size(); i++)
        {
            float coeff_single = static_cast<float>(coefficients[i]);
            QString hex_str = floatToHex(coeff_single);
            qDebug()<<"coeff_single:"<<coeff_single;

//            qDebug()<<"hex_str:"<<hex_str;

            QByteArray data;
            data.append(0xB3);
            data.append(degree - i);
            QByteArray hex_bytes = QByteArray::fromHex(hex_str.toLatin1());
            data.append(hex_bytes);
//            qDebug() << "data十六进制:" << data.toHex().toUpper();
            //enqueueMessage(id + 2, data);
            assignmentCoefficientData(id + 2,i,coeff_single);
        }

        showCoefficientData(0);

        // 验证拟合结果
        double max_error = 0;
        double total_error = 0;

        for (int i = 0; i < arrayOfadc[id].size(); i++) {
            double fitted_value = polyval(coefficients, arrayOfadc[id][i]);
            double error = fitted_value - arrayOffval[id][i];
            double abs_error = std::abs(error);

            max_error = std::max(max_error, abs_error);
            total_error += abs_error;
        }

    //    qDebug() << "\n误差统计:";
    //    qDebug() << "最大误差:" << max_error;
    //    qDebug() << "平均误差:" << (total_error / adc.size());

        // 显示多项式公式
        qDebug() << "\n3次多项式拟合公式:";
        QString formula = QString("y = %1x^3 + %2x^2 + %3x + %4")
                         .arg(coefficients[0], 0, 'E', 6)
                         .arg(coefficients[1], 0, 'E', 6)
                         .arg(coefficients[2], 0, 'E', 6)
                         .arg(coefficients[3], 0, 'E', 6);
        qDebug() << formula;
    }
}

void MainWindow::on_getSNbtn_clicked()
{
    quint32 id = ui->editCanId->text().toUInt();
    getSN(id);
}

void MainWindow::on_setSNbtn_clicked()
{
    quint32 id = ui->editCanId->text().toUInt();
    QString snStr = ui->editSN->text();
    QByteArray SNdata = snStr.toUtf8();

    // 创建并填充 SN_Union
    uint8_t SNbytes[30] = {0};
    int copySize = qMin(SNdata.size(), 30);
    memcpy(SNbytes, SNdata.constData(), copySize);

    // 计算需要发送的字段数（每个字段6字节，但SN_t中每个字段是48位=6字节）
    int fieldCount = (copySize + 5) / 6;  // 向上取整

    // 遍历每个字段
    for(int i = 0; i < fieldCount; i++)
    {
        QByteArray data;
        data.append(0xE5);    // 命令头
        data.append(static_cast<char>(i));  // 索引

        // 添加当前字段的6字节数据
        // 注意：不能直接访问位域，需要从字节数组中获取
        for(int j = 0; j < 6; j++)
        {
            int byteIndex = i * 6 + j;
            if(byteIndex < copySize)
            {
                data.append(SNbytes[byteIndex]);
            }
            else
            {
                data.append(static_cast<char>(0x00));  // 不足补0
            }
        }

        enqueueMessage(id, data);
        qDebug() << "send[" << i << "]: " << data.toHex(' ');
    }
}

void MainWindow::on_grabbtn_clicked()
{
    executeCount = 0;
    clearFvalData();
    F_timer->start(2000);
}

void MainWindow::on_readCoeffbtn1_clicked()
{
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB2);
        data.append(i);
        enqueueMessage(1, data);
    }
}

void MainWindow::on_readCoeffbtn2_clicked()
{
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB2);
        data.append(i);
        enqueueMessage(3, data);
    }
}

void MainWindow::on_readCoeffbtn3_clicked()
{
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB2);
        data.append(i);
        enqueueMessage(4, data);
    }
}

void MainWindow::on_readCoeffbtn4_clicked()
{
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB2);
        data.append(i);
        enqueueMessage(5, data);
    }
}

void MainWindow::on_readCoeffbtn5_clicked()
{
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB2);
        data.append(i);
        enqueueMessage(6, data);
    }
}

void MainWindow::on_writeCoeffbtn1_clicked()
{
    uint32_t intValue[4] = {0};
    float n1 = ui->coeffEdit11->text().toFloat();
    float n2 = ui->coeffEdit12->text().toFloat();
    float n3 = ui->coeffEdit13->text().toFloat();
    float n4 = ui->coeffEdit14->text().toFloat();
    memcpy(&intValue[0], &n1, sizeof(float));
    memcpy(&intValue[1], &n2, sizeof(float));
    memcpy(&intValue[2], &n3, sizeof(float));
    memcpy(&intValue[3], &n4, sizeof(float));
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB3);
        data.append(i);
        data.append(static_cast<char>(intValue[i] & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 8) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 16) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 24) & 0xFF));
        enqueueMessage(2,data);
        enqueueMessage(1,data);
    }
}

void MainWindow::on_writeCoeffbtn2_clicked()
{
    uint32_t intValue[4] = {0};
    float n1 = ui->coeffEdit21->text().toFloat();
    float n2 = ui->coeffEdit22->text().toFloat();
    float n3 = ui->coeffEdit23->text().toFloat();
    float n4 = ui->coeffEdit24->text().toFloat();
    memcpy(&intValue[0], &n1, sizeof(float));
    memcpy(&intValue[1], &n2, sizeof(float));
    memcpy(&intValue[2], &n3, sizeof(float));
    memcpy(&intValue[3], &n4, sizeof(float));
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB3);
        data.append(i);
        data.append(static_cast<char>(intValue[i] & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 8) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 16) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 24) & 0xFF));
        enqueueMessage(3,data);
    }
}

void MainWindow::on_writeCoeffbtn3_clicked()
{
    uint32_t intValue[4] = {0};
    float n1 = ui->coeffEdit31->text().toFloat();
    float n2 = ui->coeffEdit32->text().toFloat();
    float n3 = ui->coeffEdit33->text().toFloat();
    float n4 = ui->coeffEdit34->text().toFloat();
    memcpy(&intValue[0], &n1, sizeof(float));
    memcpy(&intValue[1], &n2, sizeof(float));
    memcpy(&intValue[2], &n3, sizeof(float));
    memcpy(&intValue[3], &n4, sizeof(float));
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB3);
        data.append(i);
        data.append(static_cast<char>(intValue[i] & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 8) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 16) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 24) & 0xFF));
        enqueueMessage(4,data);
    }
}

void MainWindow::on_writeCoeffbtn4_clicked()
{
    uint32_t intValue[4] = {0};
    float n1 = ui->coeffEdit41->text().toFloat();
    float n2 = ui->coeffEdit42->text().toFloat();
    float n3 = ui->coeffEdit43->text().toFloat();
    float n4 = ui->coeffEdit44->text().toFloat();
    memcpy(&intValue[0], &n1, sizeof(float));
    memcpy(&intValue[1], &n2, sizeof(float));
    memcpy(&intValue[2], &n3, sizeof(float));
    memcpy(&intValue[3], &n4, sizeof(float));
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB3);
        data.append(i);
        data.append(static_cast<char>(intValue[i] & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 8) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 16) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 24) & 0xFF));
        enqueueMessage(5,data);
    }
}

void MainWindow::on_writeCoeffbtn5_clicked()
{
    uint32_t intValue[4] = {0};
    float n1 = ui->coeffEdit51->text().toFloat();
    float n2 = ui->coeffEdit52->text().toFloat();
    float n3 = ui->coeffEdit53->text().toFloat();
    float n4 = ui->coeffEdit54->text().toFloat();
    memcpy(&intValue[0], &n1, sizeof(float));
    memcpy(&intValue[1], &n2, sizeof(float));
    memcpy(&intValue[2], &n3, sizeof(float));
    memcpy(&intValue[3], &n4, sizeof(float));
    for(int i = 0;i < 4;i++)
    {
        QByteArray data;
        data.append(0xB3);
        data.append(i);
        data.append(static_cast<char>(intValue[i] & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 8) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 16) & 0xFF));
        data.append(static_cast<char>((intValue[i] >> 24) & 0xFF));
        enqueueMessage(6,data);
    }
}

//保存数据
void MainWindow::on_saveCoeffbtn_clicked()
{
    // 验证CAN ID
    bool ok;
    quint32 id = ui->editCanId->text().toUInt(&ok, 16);
    if (!ok || id > 0x7FF) {
        QMessageBox::warning(this, "输入错误", "CAN ID必须是0-0x7FF之间的16进制数");
        ui->editCanId->setFocus();
        return;
    }


    if(ui->leftHandCheckBox->isChecked())
    {
        switch (id)
        {
        case 2:
            fval1.append(FData_t[0].add);
            adc1.append(BSQJNData[0]);
            break;
        case 3:
            fval2.append(FData_t[2]. add);
            adc2.append(BSQJNData[1]);
            break;
        case 4:
            fval3.append(FData_t[3]. add);
            adc3.append(BSQJNData[2]);
            break;
        case 5:
            fval4.append(FData_t[4]. add);
            adc4.append(BSQJNData[3]);
            break;
        case 6:
            fval5.append(FData_t[5]. add);
            adc5.append(BSQJNData[4]);
            break;
        default:
            break;
        }
    }
    else if(ui->rightHandCheckBox->isChecked())
    {
        switch (id)
        {
        case 2:
            fval1.append(FData_t[0]. add);
            adc1.append(BSQJNData[5]);
            break;
        case 3:
            fval2.append(FData_t[2]. add);
            adc2.append(BSQJNData[6]);
            break;
        case 4:
            fval3.append(FData_t[3]. add);
            adc3.append(BSQJNData[7]);
            break;
        case 5:
            fval4.append(FData_t[4]. add);
            adc4.append(BSQJNData[8]);
            break;
        case 6:
            fval5.append(FData_t[5]. add);
            adc5.append(BSQJNData[9]);
            break;
        default:
            break;
        }
    }
}

