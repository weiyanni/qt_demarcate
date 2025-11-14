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
    if (data.length() < 2) return false;

    QByteArray dataWithoutCRC = data.left(data.length() - 2);
    quint16 receivedCRC = (static_cast<quint8>(data.at(data.length() - 2)) << 8) |
                         static_cast<quint8>(data.at(data.length() - 1));

    return calculateCRC(dataWithoutCRC) == receivedCRC;
}

QByteArray ModbusRTU::buildRequestFrame(const ModbusRequest &request)
{
    QByteArray frame;
    frame.append(request.slaveAddress);
    frame.append(static_cast<quint8>(request.functionCode));
    frame.append(request.data);

    quint16 crc = calculateCRC(frame);
    frame.append(static_cast<char>((crc >> 8) & 0xFF));
    frame.append(static_cast<char>(crc & 0xFF));

    return frame;
}

bool ModbusRTU::parseResponseFrame(const QByteArray &frame, ModbusResponse &response)
{
    qDebug() << "=== 开始解析Modbus帧 ===";
    qDebug() << "帧长度:" << frame.length();
    qDebug() << "帧数据:" << frame.toHex();

    if (frame.length() < 5) {
        qDebug() << "❌ 帧长度不足5字节";
        return false;
    }

    // 检查CRC
    if (!verifyCRC(frame)) {
        qDebug() << "❌ CRC校验失败";

        // 调试CRC计算
        QByteArray dataWithoutCRC = frame.left(frame.length() - 2);
        quint16 receivedCRC = (static_cast<quint8>(frame.at(frame.length() - 2)) << 8) |
                             static_cast<quint8>(frame.at(frame.length() - 1));
        quint16 calculatedCRC = calculateCRC(dataWithoutCRC);

        qDebug() << "数据部分:" << dataWithoutCRC.toHex();
        qDebug() << "收到CRC: 0x" << QString::number(receivedCRC, 16).toUpper();
        qDebug() << "计算CRC: 0x" << QString::number(calculatedCRC, 16).toUpper();

        return false;
    }

    qDebug() << "✅ CRC校验通过";

    // 解析数据
    response.slaveAddress = static_cast<quint8>(frame.at(0));
    quint8 functionCode = static_cast<quint8>(frame.at(1));

    qDebug() << "从站地址:" << response.slaveAddress;
    qDebug() << "功能码: 0x" << QString::number(functionCode, 16).toUpper();

    if (functionCode & 0x80) {
        response.isError = true;
        response.functionCode = static_cast<ModbusFunctionCode>(functionCode & 0x7F);
        response.errorCode = static_cast<quint8>(frame.at(2));
        response.data = QByteArray();
        qDebug() << "❌ 错误响应，错误码: 0x" << QString::number(response.errorCode, 16).toUpper();
    } else {
        response.isError = false;
        response.functionCode = static_cast<ModbusFunctionCode>(functionCode);
        response.errorCode = 0;
        response.data = frame.mid(2, frame.length() - 4);
        qDebug() << "✅ 正常响应，数据长度:" << response.data.length();
    }

    qDebug() << "=== 解析完成 ===";
    return true;
}

bool ModbusRTU::sendRequest(const ModbusRequest &request)
{
    if (!m_serial->isOpen()) {
        emit errorOccurred("串口未打开");
        return false;
    }

    QByteArray frame = buildRequestFrame(request);
    qint64 bytesWritten = m_serial->write(frame);

    if (bytesWritten == frame.size()) {
        m_waitingForResponse = true;
        m_responseTimer->start(m_responseTimeout);
        return true;
    } else {
        emit errorOccurred("发送数据失败");
        return false;
    }
}

void ModbusRTU::onReadyRead()
{
    QByteArray receivedData = m_serial->readAll();

    qDebug() << "🔹 onReadyRead - 等待响应:" << m_waitingForResponse;
    qDebug() << "🔹 收到数据长度:" << receivedData.length();
    qDebug() << "🔹 接收缓冲区长度:" << m_receiveBuffer.length();

    // 发射原始数据接收信号
    emit rawDataReceived(receivedData);

    // 原有的 Modbus 协议处理
    m_receiveBuffer.append(receivedData);

    if (m_waitingForResponse && m_receiveBuffer.length() >= 5) {
        qDebug() << "🔹 尝试解析响应帧...";
        ModbusResponse response;

        if (parseResponseFrame(m_receiveBuffer, response)) {
            qDebug() << "🎉 解析成功，准备发射responseReceived信号";
            m_receiveBuffer.clear();
            m_responseTimer->stop();
            m_waitingForResponse = false;
            emit responseReceived(response);
            qDebug() << "✅ 信号已发射";
        } else {
            qDebug() << "❌ 解析失败";
        }
    } else {
        qDebug() << "🔹 不满足解析条件";
    }
}

void ModbusRTU::onResponseTimeout()
{
    m_waitingForResponse = false;
    emit errorOccurred("Modbus 响应超时");
}

bool ModbusRTU::readHoldingRegisters(quint8 slaveAddress, quint16 startAddress, quint16 quantity, QVector<quint16> &registers)
{
    if (quantity < 1 || quantity > 125) {
        emit errorOccurred("寄存器数量必须在 1-125 之间");
        return false;
    }

    ModbusRequest request;
    request.slaveAddress = slaveAddress;
    request.functionCode = MODBUS_READ_HOLDING_REGISTERS;
    request.transactionId = ++m_transactionId;

    request.data.append(static_cast<char>((startAddress >> 8) & 0xFF));
    request.data.append(static_cast<char>(startAddress & 0xFF));
    request.data.append(static_cast<char>((quantity >> 8) & 0xFF));
    request.data.append(static_cast<char>(quantity & 0xFF));

    QEventLoop loop;
    bool success = false;
    QMetaObject::Connection connection;

    auto responseHandler = [&](const ModbusResponse &response) {
        if (response.slaveAddress == slaveAddress &&
            response.functionCode == MODBUS_READ_HOLDING_REGISTERS &&
            !response.isError) {
            registers = byteArrayToRegisterVector(response.data);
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

