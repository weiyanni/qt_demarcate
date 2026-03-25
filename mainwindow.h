#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QQueue>
#include <QPair>
#include "pcanmanager.h"

QT_BEGIN_NAMESPACE
class ModbusRTU;
struct ModbusResponse;
namespace Ui {
class MainWindow;
}


QT_END_NAMESPACE

// 定义电机减速比宏定义
#define MOTOR_REDUCTION_RATIO_1 21.78
#define MOTOR_REDUCTION_RATIO_2 6
#define MOTOR_REDUCTION_RATIO_3 6

#define ANGLE_1 134.9
#define ANGLE_2 40
#define ANGLE_3 87
#define ANGLE_4 90
#define ANGLE_5 90
#define ANGLE_6 88.5

typedef struct
{
    uint64_t cmd:8;  // 前面的CMD
    uint64_t status:8;  // 故障状态
    uint64_t P:12;  // 当前位置, 0-4095 对应 0 到满行程
    uint64_t V:12;  // 当前速度, -2048~2047 单位 0.001 行程/s
    uint64_t l:12;  // 当前电流, -2048~2047 单位 0.001A
    uint64_t F:12;  // 指尖触觉值, 0-4095 单位 0.01N
} MFingerInfo_t;

typedef struct
{
    uint32_t L_exp;//预期行程下限
    uint16_t S_exp;//预期行程
    uint32_t H_exp;//预期行程上限 2830 1460 1390 1440 1450 1460
    uint32_t P_exp;//预期脉冲 4095 1228 3530 3412 3412 3470
    uint32_t L_real;//实际行程下限
    uint32_t S_real;//实际行程
    uint32_t H_real;//实际行程上限
    uint16_t P_real;//实际脉冲
} Travel_t;

typedef struct
{
    uint64_t n1:48;
    uint64_t n2:48;
    uint64_t n3:48;
    uint64_t n4:48;
    uint64_t n5:48;
} SN_t;

typedef struct
{
    uint32_t fingertip;
    uint32_t fingerPulp;
    uint32_t add;
} FData_t;

typedef struct
{
    uint64_t n1:48;
    uint64_t n2:48;
    uint64_t n3:48;
    uint64_t n4:48;
    uint64_t n5:48;
} Versions_t;

typedef struct
{
    float  coefficient1[4];
    float  coefficient2[4];
    float  coefficient3[4];
    float  coefficient4[4];
    float  coefficient5[4];
} Coefficient_t;

enum class Travel {
    TravelS,
    TravelL,
};

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();
    bool exportTravelArrayWithDialog(Travel_t travel[], QWidget *parent = nullptr);
    void getSN(int ID);
    void setSN(int ID);
    void getVersions(int ID);

private slots:
    void on_btnInitialize_clicked();
    void on_btnUninitialize_clicked();
    void on_btnSend_clicked();
    void on_btnClearMessages_clicked();
    // 删除开始/停止接收的槽函数

    void onMessageReceived(quint32 id, const QByteArray &data, quint64 timestamp);
    void onErrorOccurred(const QString &error);
    void onStatusChanged(const QString &status);

    void on_SearchButton_clicked();
    void sendNextSearchFrame();

    void on_bntExecute2_clicked();

    void on_btnClearFault_clicked();

    void on_btnRestoration_clicked();

    void on_bntExecute1_clicked();

    void on_btnGetData_clicked();

    void on_btnGetTrabel_clicked();

    void on_btnSetTrabel_clicked();

    void on_btnBack_clicked();

    void on_btnSetLow_clicked();

    void on_btnGetData_1_clicked();

    void on_btnBack_1_clicked();

    void on_btnSetLow_1_clicked();

    void refreshSerialPorts();

    void onResponseReceived_RTU(const ModbusResponse &response);
    void onErrorOccurred_RTU(const QString &error);
    void onConnectionStatusChanged_RTU(bool connected);

    void on_refreshPortsButton_clicked();

    void on_connectButton_clicked();

    void on_disconnectButton_clicked();

    void on_sendDataButton_clicked();

    void on_clearLogButton_clicked();

    void on_btnGetBSQJNData_clicked(bool checked);

    void on_zeroCalibrationbtn_clicked();

    void on_repotFeelingrbtn_clicked();

    void on_tab2Executebtn_clicked();

    void on_tab2Resetbtn_clicked();

    void on_stopRepotFeelingrbtn_clicked();

    void on_btnSetTrabel1_clicked();

    void on_btnSaveConfig_clicked();

    void on_executebtn_clicked();

    void on_getSNbtn_clicked();

    void on_setSNbtn_clicked();

    void on_grabbtn_clicked();

    void onFTimerTimeout();

    void on_readCoeffbtn1_clicked();

    void on_readCoeffbtn2_clicked();

    void on_readCoeffbtn3_clicked();

    void on_readCoeffbtn4_clicked();

    void on_readCoeffbtn5_clicked();

    void on_writeCoeffbtn1_clicked();

    void on_writeCoeffbtn2_clicked();

    void on_writeCoeffbtn3_clicked();

    void on_writeCoeffbtn4_clicked();

    void on_writeCoeffbtn5_clicked();

    void on_saveCoeffbtn_clicked();

private:
    Ui::MainWindow *ui;
    PCANManager *m_pcanManager;
    ModbusRTU *m_modbus;

    int m_rxCount;
    int m_txCount;
    QTimer* m_searchTimer;
    quint32 m_currentSearchId;
    quint32 m_searchEndId;
    QByteArray m_searchData;
    quint32 m_currentTravel = 0; // 当前行程值
    MFingerInfo_t handInfo[6];//存放电机状态信息
    SN_t SN_t;
    FData_t FData_t[6];
    QString SN;
    Versions_t Versions_t;
    QString Versions;
    Coefficient_t Coefficient;
    QQueue<QPair<quint32, QByteArray>> m_sendQueue; // 存储待发送的 ID 和数据
    bool m_isWaitingForResponse = false;           // 标志是否正在等待回复

    Travel_t  travel[6] = {
    //预期行程下限  预期行程    预期行程上限 预期脉冲 实际行程下限 实际行程   实际行程上限 实际脉冲
        {30, 2742, 0, 2850, 0, 0, 0, 0},    // [0]
        {20, 1306, 0, 1520, 0, 0, 0, 0},    // [1]
        {20, 1263, 0, 3750, 0, 0, 0, 0},    // [2]食指
        {20, 1306, 0, 3550, 0, 0, 0, 0},    // [3]
        {20, 1306, 0, 3550, 0, 0, 0, 0},    // [4]
        {20, 1285, 0, 3600, 0, 0, 0, 0}     // [5]
    };//存放行程信息

    Travel_t  travel2[6] = {
    //预期行程下限  预期行程    预期行程上限 预期脉冲 实际行程下限 实际行程   实际行程上限 实际脉冲
        {30, (int)(130*MOTOR_REDUCTION_RATIO_2), 0, (int)(97/140*4095), 0, 0, 0, 0},    // [0]
        {20, (int)(60*MOTOR_REDUCTION_RATIO_2), 0, (int)(15/40*4095), 0, 0, 0, 0},    // [1]
        {20, (int)(58*MOTOR_REDUCTION_RATIO_2), 0, (int)(78/90*4095), 0, 0, 0, 0},    // [2]食指
        {20, (int)(60*MOTOR_REDUCTION_RATIO_2), 0, (int)(78/90*4095), 0, 0, 0, 0},    // [3]
        {20, (int)(60*MOTOR_REDUCTION_RATIO_2), 0, (int)(78/90*4095), 0, 0, 0, 0},    // [4]
        {20, (int)(59*MOTOR_REDUCTION_RATIO_2), 0, (int)(78 / 89.5 * 4095), 0, 0, 0, 0}     // [5]
    };//存放行程信息

    Travel_t  travel_ant[6] = {
    //预期行程下限  预期行程    预期行程上限 预期脉冲 实际行程下限 实际行程   实际行程上限 实际脉冲
        {30, 2713, 0, 2850, 0, 0, 0, 0},    // [0]
        {20, 1241, 0, 1520, 0, 0, 0, 0},    // [1]
        {20, 1234, 0, 3750, 0, 0, 0, 0},    // [2]食指
        {20, 1285, 0, 3550, 0, 0, 0, 0},    // [3]
        {20, 1285, 0, 3550, 0, 0, 0, 0},    // [4]
        {20, 1285, 0, 3550, 0, 0, 0, 0}     // [5]

    };//存放行程信息
    QVector<QVector<double>> arrayOffval;
    QVector<QVector<double>> arrayOfadc;
//    QVector<double> adc = {5,370,1300,2150,2850,3150,3600,4700};
//    QVector<double> fval = {0,3.92,7.84,11.76,14.7,16.66,19.6,23.52};
    QVector<double> adc1;
    QVector<double> fval1;
    QVector<double> adc2;
    QVector<double> fval2;
    QVector<double> adc3;
    QVector<double> fval3;
    QVector<double> adc4;
    QVector<double> fval4;
    QVector<double> adc5;
    QVector<double> fval5;
    double BSQJNData[12];
    QTimer *F_timer;
    int executeCount;
    int timerMaxCount = 17;
    void setupConnections();
    void updateButtonStates();
    void update485ButtonStates();
    void updateCounters();
    void variabelInit();
    void parseMFingerInfo(quint32 id,const QByteArray &data);
    void TravelDataWrit();
    void setLow();

    //void setupConnections();
    void setupInitialValues();
    QStringList getAvailableSerialPorts();
    void appendLog(const QString &message, bool isError = false);

    // 新增：数据转换函数
    QByteArray hexStringToByteArray(const QString &hexString);
    QString byteArrayToHexString(const QByteArray &data);

    QVector<quint16> byteArrayToRegisterVector(const QByteArray &data);
    QString getModbusErrorDescription(quint8 errorCode);
    void parse12ChannelPressureData(const ModbusResponse &response);

    void startTimerSend();
    void stopTimerSend();
    void sendTimerData();
    void startTimerFdata();
    void stopTimerFdata();
    void sendTimerFData();
    quint16 calculateCRC(const QByteArray &data);
    bool validateCRC(const QByteArray &data);
    void updatePressureDisplay(int channel, double value, const QString &status);
    void updataFeelingEdit(quint32 id,uint32_t F);
    void getPolyfitData();
    void updataFvalData(void);
    void clearFvalData(void);
    void clearCoefficientData(void);
    void showCoefficientData(int id);
    void assignmentCoefficientData(int id,int index,float data);
    void printFvalData(void);
    void enqueueMessage(quint32 id, const QByteArray &data);
    void sendNextMessage();
    void PrintLog(QString message);
    void PrintLog2(QString message);

    QTimer *m_sendTimer;
    QTimer * m_FdataTimer;
    int m_sendInterval;
    int m_sendCount;

};

#endif // MAINWINDOW_H
