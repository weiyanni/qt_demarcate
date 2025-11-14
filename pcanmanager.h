#ifndef PCANMANAGER_H
#define PCANMANAGER_H

#include <QObject>
#include <QTimer>
#include <QDebug>
#include <PCANBasic.h>

class PCANManager : public QObject
{
    Q_OBJECT

public:
    explicit PCANManager(QObject *parent = nullptr);
    ~PCANManager();

    // PCAN操作函数
    bool initialize(TPCANBaudrate baudrate = PCAN_BAUD_500K);
    void uninitialize();
    bool sendMessage(quint32 id, const QByteArray &data);
    bool isInitialized() const { return m_initialized; }

    // 开始/停止接收函数需要是公开的
    void startReceiving();
    void stopReceiving();

    // 获取错误信息
    QString getErrorString(TPCANStatus status);

signals:
    void messageReceived(quint32 id, const QByteArray &data, quint64 timestamp);
    void errorOccurred(const QString &error);
    void statusChanged(const QString &status);

private slots:
    void readMessages();

private:
    TPCANHandle m_channel;
    bool m_initialized;
    QTimer *m_readTimer;
};

#endif // PCANMANAGER_H
