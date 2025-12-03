#ifndef MODBUSRTU_H
#define MODBUSRTU_H

#include <QObject>
#include <QSerialPort>
#include <QSerialPortInfo>
#include <QTimer>
#include <QQueue>
#include <QVector>
#include <QMap>
#include <functional>

// Modbus 功能码
enum ModbusFunctionCode {
    MODBUS_READ_COILS = 0x01,
    MODBUS_READ_DISCRETE_INPUTS = 0x02,
    MODBUS_READ_HOLDING_REGISTERS = 0x03,
    MODBUS_READ_INPUT_REGISTERS = 0x04,
    MODBUS_WRITE_SINGLE_COIL = 0x05,
    MODBUS_WRITE_SINGLE_REGISTER = 0x06,
    MODBUS_WRITE_MULTIPLE_COILS = 0x0F,
    MODBUS_WRITE_MULTIPLE_REGISTERS = 0x10
};

// Modbus 请求结构
struct ModbusRequest {
    quint8 slaveAddress;
    ModbusFunctionCode functionCode;
    QByteArray data;
    quint16 transactionId;
};

// Modbus 响应结构
struct ModbusResponse {
    quint8 slaveAddress;
    ModbusFunctionCode functionCode;
    QByteArray data;
    bool isError;
    quint8 errorCode;
};

class ModbusRTU : public QObject
{
    Q_OBJECT

public:
    explicit ModbusRTU(QObject *parent = nullptr);
    ~ModbusRTU();

    // 串口操作
    bool openPort(const QString &portName, int baudRate = 9600);
    void closePort();
    bool isConnected() const;

    // Modbus 功能
    void readHoldingRegisters(quint8 slaveAddress, quint16 startAddress, quint16 quantity,std::function<void(bool, const QVector<quint16>&)> callback);
    bool writeSingleRegister(quint8 slaveAddress, quint16 address, quint16 value);
    bool writeMultipleRegisters(quint8 slaveAddress, quint16 startAddress, const QVector<quint16> &values);

    // 配置
    void setResponseTimeout(int timeoutMs) { m_responseTimeout = timeoutMs; }
    int responseTimeout() const { return m_responseTimeout; }

    bool sendRawData(const QByteArray &data);
    // CRC 计算
    quint16 calculateCRC(const QByteArray &data);
    bool verifyCRC(const QByteArray &data);
    quint16 getNextTransactionId() { return ++m_transactionId; }
    quint16 getCurrentTransactionId() const { return m_transactionId; }
    bool sendRequest(const ModbusRequest &request);
    // 检查是否有未完成的请求
    bool isRequestInProgress() const;

private slots:
    void onReadyRead();
    void onResponseTimeout();

private:
    QSerialPort *m_serial;
    QTimer *m_responseTimer;
    QByteArray m_receiveBuffer;

    quint16 m_transactionId;
    int m_responseTimeout;
    bool m_waitingForResponse;
    ModbusRequest m_pendingRequest;


    QMap<quint16, std::function<void(const ModbusResponse&)>> m_pendingequests;

    // 帧处理
    QByteArray buildRequestFrame(const ModbusRequest &request);
    bool parseResponseFrame(const QByteArray &frame, ModbusResponse &response);


    // 数据转换
    QByteArray registerVectorToByteArray(const QVector<quint16> &registers);
    QVector<quint16> byteArrayToRegisterVector(const QByteArray &data);
    int findCompleteFrame(const QByteArray &data);

signals:
    void responseReceived(const ModbusResponse &response);
    void errorOccurred(const QString &error);
    void connectionStatusChanged(bool connected);

    void rawDataSent(const QByteArray &data);
    void rawDataReceived(const QByteArray &data);
};

#endif // MODBUSRTU_H
