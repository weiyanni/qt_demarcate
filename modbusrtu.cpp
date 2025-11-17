#include "modbusrtu.h"
#include <QDebug>
#include <QEventLoop>

ModbusRTU::ModbusRTU(QObject *parent) : QObject(parent)
    , m_transactionId(0)
    , m_responseTimeout(1000)
    , m_waitingForResponse(false)
{
    m_serial = new QSerialPort(this);
    m_responseTimer = new QTimer(this);
    m_responseTimer->setSingleShot(true);

    connect(m_serial, &QSerialPort::readyRead, this, &ModbusRTU::onReadyRead);
    connect(m_responseTimer, &QTimer::timeout, this, &ModbusRTU::onResponseTimeout);
}

ModbusRTU::~ModbusRTU()
{
    closePort();
}

bool ModbusRTU::openPort(const QString &portName, int baudRate)
{
    if (m_serial->isOpen()) {
        m_serial->close();
    }

    m_serial->setPortName(portName);
    m_serial->setBaudRate(baudRate);
    m_serial->setDataBits(QSerialPort::Data8);
    m_serial->setParity(QSerialPort::NoParity);
    m_serial->setStopBits(QSerialPort::OneStop);
    m_serial->setFlowControl(QSerialPort::NoFlowControl);

    if (m_serial->open(QIODevice::ReadWrite)) {
        emit connectionStatusChanged(true);
        return true;
    } else {
        emit errorOccurred("无法打开串口: " + m_serial->errorString());
        return false;
    }
}

void ModbusRTU::closePort()
{
    if (m_serial->isOpen()) {
        m_serial->close();
        emit connectionStatusChanged(false);
    }
}

bool ModbusRTU::isConnected() const
{
    return m_serial->isOpen();
}

quint16 ModbusRTU::calculateCRC(const QByteArray &data)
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

bool ModbusRTU::verifyCRC(const QByteArray &data)
{
    if (data.length() < 2) {
        qDebug() << "❌ CRC验证失败: 数据长度不足2字节";
        return false;
    }

    QByteArray dataWithoutCRC = data.left(data.length() - 2);

    // 修复：Modbus CRC是小端序，低位在前，高位在后
    quint8 crcLow = static_cast<quint8>(data.at(data.length() - 2));  // 低位字节
    quint8 crcHigh = static_cast<quint8>(data.at(data.length() - 1)); // 高位字节
    quint16 receivedCRC = (crcHigh << 8) | crcLow;  // 注意：高位在后！

    quint16 calculatedCRC = calculateCRC(dataWithoutCRC);

    bool result = (calculatedCRC == receivedCRC);
    return result;
}

QByteArray ModbusRTU::buildRequestFrame(const ModbusRequest &request)
{
    QByteArray frame;
    frame.append(request.slaveAddress);
    frame.append(static_cast<quint8>(request.functionCode));
    frame.append(request.data);

    quint16 crc = calculateCRC(frame);

    // 修复：CRC小端序，低位在前
    frame.append(static_cast<char>(crc & 0xFF));        // 低位
    frame.append(static_cast<char>((crc >> 8) & 0xFF)); // 高位

    return frame;
}

bool ModbusRTU::parseResponseFrame(const QByteArray &frame, ModbusResponse &response)
{
    qDebug() << "帧长度:" << frame.length();
    qDebug() << "帧数据:" << frame.toHex();

    if (frame.length() < 5) {
        qDebug() << "❌ 帧长度不足5字节";
        return false;
    }

    // 检查CRC
    if (!verifyCRC(frame)) {
        qDebug() << "❌ CRC校验失败";
        return false;
    }

    // 解析数据
    response.slaveAddress = static_cast<quint8>(frame.at(0));
    quint8 functionCode = static_cast<quint8>(frame.at(1));

    qDebug() << "从站地址:" << response.slaveAddress;
    qDebug() << "功能码: 0x" << QString::number(functionCode, 16).toUpper();

    if (functionCode & 0x80) {
        // 错误响应
        response.isError = true;
        response.functionCode = static_cast<ModbusFunctionCode>(functionCode & 0x7F);
        response.errorCode = static_cast<quint8>(frame.at(2));
        response.data = QByteArray();
        qDebug() << "❌ 错误响应，错误码: 0x" << QString::number(response.errorCode, 16).toUpper();
    } else {
        // 正常响应
        response.isError = false;
        response.functionCode = static_cast<ModbusFunctionCode>(functionCode);
        response.errorCode = 0;

        // 检查是否是12通道压力传感器数据格式
        // 格式：地址1 + 功能码1 + 数据长度2 + 数据48 + CRC2 = 54字节
        // 但实际收到53字节，可能是数据长度字段的处理方式不同
        if (functionCode == MODBUS_READ_HOLDING_REGISTERS && frame.length() >= 54) {
            // 标准12通道格式
            quint16 dataLength = (static_cast<quint8>(frame.at(2)) << 8) |
                                static_cast<quint8>(frame.at(3));

            qDebug() << "🔍 检测到12通道数据格式，数据长度字段:" << dataLength;

            if (dataLength == 0x30) { // 48字节
                // 提取48字节的通道数据（从第4字节开始）
                response.data = frame.mid(4, 48);
                qDebug() << "✅ 12通道数据解析成功，数据长度:" << response.data.length();
            } else {
                // 其他格式，使用标准Modbus解析
                response.data = frame.mid(2, frame.length() - 4);
                qDebug() << "✅ 标准Modbus响应，数据长度:" << response.data.length();
            }
        } else if (functionCode == MODBUS_READ_HOLDING_REGISTERS && frame.length() == 53) {
            // 特殊处理53字节格式（可能是数据长度字段的处理方式不同）
            // 假设数据从第3字节开始，共48字节
            response.data = frame.mid(3, 48);
            qDebug() << "✅ 53字节格式12通道数据解析成功，数据长度:" << response.data.length();
        } else {
            // 标准Modbus格式
            response.data = frame.mid(2, frame.length() - 4);
            qDebug() << "✅ 正常响应，数据长度:" << response.data.length();
        }
    }
    return true;
}

bool ModbusRTU::sendRequest(const ModbusRequest &request)
{
    if (!m_serial->isOpen()) {
        emit errorOccurred("串口未打开");
        return false;
    }

    if (m_waitingForResponse) {
        emit errorOccurred("已有请求在处理中");
        return false;
    }

    QByteArray frame = buildRequestFrame(request);
    qint64 bytesWritten = m_serial->write(frame);

    if (bytesWritten == frame.size()) {
        m_waitingForResponse = true;
        m_responseTimer->start(m_responseTimeout);
        qDebug() << "📤 发送请求，设置等待响应: true";
        return true;
    } else {
        emit errorOccurred("发送数据失败");
        return false;
    }
}

int ModbusRTU::findCompleteFrame(const QByteArray &data)
{
    if (data.length() < 5) {
        return -1;
    }

    // 首先检查是否是12通道压力传感器数据格式
    // 这种格式的固定长度是：1(地址) + 1(功能码) + 2(数据长度) + 48(数据) + 2(CRC) = 54字节
    if (data.length() >= 54) {
        QByteArray potentialFrame = data.left(54);

        // 检查数据长度字段是否为0x0030（48字节）
        quint16 dataLength = (static_cast<quint8>(potentialFrame.at(2)) << 8) |
                            static_cast<quint8>(potentialFrame.at(3));

        if (dataLength == 0x30 && verifyCRC(potentialFrame)) {
            qDebug() << "✅ 找到12通道压力传感器数据帧，长度: 54字节";
            return 54;
        }
    }

    // 如果不是12通道格式，回退到标准Modbus帧查找
    for (int i = 5; i <= data.length() && i <= 256; i++) {
        QByteArray frame = data.left(i);

        if (verifyCRC(frame)) {
            qDebug() << "✅ 找到标准Modbus帧，长度:" << i;
            return i;
        }
    }

    return -1;
}

void ModbusRTU::onReadyRead()
{
    QByteArray receivedData = m_serial->readAll();
    emit rawDataReceived(receivedData);
    m_receiveBuffer.append(receivedData);

    // 无论是否在等待响应，都尝试解析有效帧
    if (m_receiveBuffer.length() >= 5) {
        qDebug() << "🔹 尝试解析数据帧...";

        // 查找可能的完整帧
        int frameLength = findCompleteFrame(m_receiveBuffer);
        qDebug() << "🔹 findCompleteFrame 返回:" << frameLength;

        if (frameLength > 0) {
            QByteArray frame = m_receiveBuffer.left(frameLength);

            ModbusResponse response;

            if (parseResponseFrame(frame, response)) {
                m_receiveBuffer.remove(0, frameLength);

                if (m_waitingForResponse) {
                    m_responseTimer->stop();
                    m_waitingForResponse = false;
                }

                // 发射信号前添加调试信息
                emit responseReceived(response);

            }
        } else {
            qDebug() << "❌ 未找到完整帧，frameLength =" << frameLength;

            // 显示缓冲区内容帮助调试
            if (m_receiveBuffer.length() > 0) {
                qDebug() << "🔍 当前缓冲区内容:" << m_receiveBuffer.toHex();
                qDebug() << "🔍 缓冲区长度:" << m_receiveBuffer.length();
            }
        }
    } else {
        qDebug() << "🔹 数据长度不足，需要至少5字节，当前:" << m_receiveBuffer.length();
    }
}

void ModbusRTU::onResponseTimeout()
{
    m_waitingForResponse = false;
    emit errorOccurred("Modbus 响应超时");
}

// 修改 readHoldingRegisters 为异步方式
void ModbusRTU::readHoldingRegisters(quint8 slaveAddress, quint16 startAddress, quint16 quantity,
                                   std::function<void(bool, const QVector<quint16>&)> callback)
{
    if (quantity < 1 || quantity > 125) {
        emit errorOccurred("寄存器数量必须在 1-125 之间");
        callback(false, QVector<quint16>());
        return;
    }

    ModbusRequest request;
    request.slaveAddress = slaveAddress;
    request.functionCode = MODBUS_READ_HOLDING_REGISTERS;
    request.transactionId = ++m_transactionId;

    request.data.append(static_cast<char>((startAddress >> 8) & 0xFF));
    request.data.append(static_cast<char>(startAddress & 0xFF));
    request.data.append(static_cast<char>((quantity >> 8) & 0xFF));
    request.data.append(static_cast<char>(quantity & 0xFF));

    // 连接一次性响应处理
    auto connection = std::make_shared<QMetaObject::Connection>();
    *connection = connect(this, &ModbusRTU::responseReceived,
        [=](const ModbusResponse &response) {
            if (response.slaveAddress == slaveAddress &&
                response.functionCode == MODBUS_READ_HOLDING_REGISTERS) {

                disconnect(*connection);

                if (!response.isError) {
                    QVector<quint16> registers = byteArrayToRegisterVector(response.data);
                    callback(true, registers);
                } else {
                    emit errorOccurred(QString("Modbus错误码: 0x%1").arg(response.errorCode, 2, 16, QLatin1Char('0')));
                    callback(false, QVector<quint16>());
                }
            }
        });

    if (!sendRequest(request)) {
        disconnect(*connection);
        callback(false, QVector<quint16>());
    }
}

bool ModbusRTU::writeSingleRegister(quint8 slaveAddress, quint16 address, quint16 value)
{
    ModbusRequest request;
    request.slaveAddress = slaveAddress;
    request.functionCode = MODBUS_WRITE_SINGLE_REGISTER;
    request.transactionId = ++m_transactionId;

    request.data.append(static_cast<char>((address >> 8) & 0xFF));
    request.data.append(static_cast<char>(address & 0xFF));
    request.data.append(static_cast<char>((value >> 8) & 0xFF));
    request.data.append(static_cast<char>(value & 0xFF));

    QEventLoop loop;
    bool success = false;
    QMetaObject::Connection connection;

    auto responseHandler = [&](const ModbusResponse &response) {
        if (response.slaveAddress == slaveAddress &&
            response.functionCode == MODBUS_WRITE_SINGLE_REGISTER &&
            !response.isError) {
            success = true;
        }
        loop.quit();
    };

    connection = connect(this, &ModbusRTU::responseReceived, &loop, responseHandler);
    QTimer::singleShot(m_responseTimeout + 100, &loop, &QEventLoop::quit);

    if (!sendRequest(request)) {
        disconnect(connection);
        return false;
    }

    loop.exec();
    disconnect(connection);

    return success;
}

QVector<quint16> ModbusRTU::byteArrayToRegisterVector(const QByteArray &data)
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

// 在 ModbusRTU 类中添加实现：
bool ModbusRTU::sendRawData(const QByteArray &data)
{
    if (!m_serial->isOpen()) {
        emit errorOccurred("串口未打开");
        return false;
    }

    qint64 bytesWritten = m_serial->write(data);
    if (bytesWritten == data.size()) {
        emit rawDataSent(data);
        return true;
    } else {
        emit errorOccurred("发送原始数据失败");
        return false;
    }
}

