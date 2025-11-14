#include "pcanmanager.h"
#include <QDateTime>
PCANManager::PCANManager(QObject *parent)
    : QObject(parent)
    , m_channel(PCAN_USBBUS1)
    , m_initialized(false)
    , m_readTimer(new QTimer(this))
{
    connect(m_readTimer, &QTimer::timeout, this, &PCANManager::readMessages);
    m_readTimer->setInterval(10); // 10ms读取间隔
}

PCANManager::~PCANManager()
{
    uninitialize();
}

bool PCANManager::initialize(TPCANBaudrate baudrate)
{
    if (m_initialized) {
        uninitialize();
    }

    TPCANStatus status = CAN_Initialize(m_channel, baudrate, 0, 0, 0);

    if (status != PCAN_ERROR_OK) {
        emit errorOccurred(QString("初始化失败: %1").arg(getErrorString(status)));
        return false;
    }

    m_initialized = true;
    emit statusChanged("PCAN初始化成功");
    qDebug() << "PCAN initialized successfully";
    return true;
}

void PCANManager::uninitialize()
{
    if (m_initialized) {
        stopReceiving();
        CAN_Uninitialize(m_channel);
        m_initialized = false;
        emit statusChanged("PCAN已关闭");
        qDebug() << "PCAN uninitialized";
    }
}

bool PCANManager::sendMessage(quint32 id, const QByteArray &data)
{
    if (!m_initialized) {
        emit errorOccurred("PCAN未初始化");
        return false;
    }

    if (data.size() > 8) {
        emit errorOccurred("数据长度不能超过8字节");
        return false;
    }

    TPCANMsg message;
    message.ID = id;
    message.MSGTYPE = PCAN_MESSAGE_STANDARD; // 标准帧
    message.LEN = data.size();

    // 复制数据
    for (int i = 0; i < data.size(); ++i) {
        message.DATA[i] = static_cast<BYTE>(data[i]);
    }

    TPCANStatus status = CAN_Write(m_channel, &message);

    if (status != PCAN_ERROR_OK) {
        emit errorOccurred(QString("发送失败: %1").arg(getErrorString(status)));
        return false;
    }

    return true;
}

void PCANManager::startReceiving()
{
    if (!m_initialized) {
        emit errorOccurred("PCAN未初始化，无法开始接收");
        return;
    }

    m_readTimer->start();
    emit statusChanged("开始接收CAN消息");
    qDebug() << "Started receiving CAN messages";
}

void PCANManager::stopReceiving()
{
    m_readTimer->stop();
    qDebug() << "Stopped receiving CAN messages";
}

void PCANManager::readMessages()
{
    if (!m_initialized) {
        return;
    }

    TPCANMsg message;
    TPCANTimestamp timestamp;

    // 读取所有可用消息
    while (CAN_Read(m_channel, &message, &timestamp) == PCAN_ERROR_OK) {
        QByteArray data;
        for (int i = 0; i < message.LEN; ++i) {
            data.append(static_cast<char>(message.DATA[i]));
        }

        quint64 ts = (static_cast<quint64>(timestamp.millis) << 32) | timestamp.micros;

        emit messageReceived(message.ID, data, ts);

        qDebug() << "Message received - ID:" << QString::number(message.ID, 16)
                 << "Data:" << data.toHex();
    }
}

QString PCANManager::getErrorString(TPCANStatus status)
{
    switch (status) {
    case PCAN_ERROR_OK: return "操作成功";
    case PCAN_ERROR_XMTFULL: return "发送缓冲区满";
    case PCAN_ERROR_OVERRUN: return "总线过载";
    case PCAN_ERROR_BUSLIGHT: return "总线错误(轻)";
    case PCAN_ERROR_BUSHEAVY: return "总线错误(重)";
    case PCAN_ERROR_BUSOFF: return "总线关闭";
    case PCAN_ERROR_ANYBUSERR: return "总线错误";
    case PCAN_ERROR_QRCVEMPTY: return "接收队列空";
    case PCAN_ERROR_QOVERRUN: return "接收队列溢出";
    case PCAN_ERROR_QXMTFULL: return "发送队列满";
    case PCAN_ERROR_REGTEST: return "寄存器测试失败";
    case PCAN_ERROR_NODRIVER: return "驱动程序未找到";
    case PCAN_ERROR_HWINUSE: return "硬件正在使用";
    case PCAN_ERROR_NETINUSE: return "网络在使用中";
    case PCAN_ERROR_ILLHW: return "硬件无效";
    case PCAN_ERROR_ILLNET: return "网络无效";
    case PCAN_ERROR_ILLCLIENT: return "客户端无效";
    //case PCAN_ERROR_ILLHANDLE: return "句柄无效";
    case PCAN_ERROR_RESOURCE: return "资源不足";
    case PCAN_ERROR_ILLPARAMTYPE: return "参数类型无效";
    case PCAN_ERROR_ILLPARAMVAL: return "参数值无效";
    case PCAN_ERROR_UNKNOWN: return "未知错误";
    case PCAN_ERROR_INITIALIZE: return "初始化失败";
    case PCAN_ERROR_CAUTION: return "操作警告";
    default: return QString("未知错误代码: %1").arg(status);
    }
}
