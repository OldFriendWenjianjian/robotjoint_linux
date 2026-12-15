#pragma once
#include "devicesession.h"
#include "parameterprofile.h"
#include <QMainWindow>
#include <QMap>
#include <QElapsedTimer>
#include <functional>
class QLabel;
class QComboBox;
class QSpinBox;
class QPushButton;
class QPlainTextEdit;
class QTabWidget;
class QCloseEvent;
class QFormLayout;
class QCheckBox;
class QDoubleSpinBox;
class QResizeEvent;
class QProgressBar;
class QTimer;
class AngleGauge;
class TrendPlot;
class FirmwareFlasher;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent=nullptr);
    void showPreviewData();
    // Yes/no question before the arm turns by itself; tests answer without a dialog.
    void setConfirmation(std::function<bool(const QString &question)> confirm) { m_confirm=std::move(confirm); }
protected:
    void closeEvent(QCloseEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;
    bool eventFilter(QObject *watched, QEvent *event) override;
private:
    // Swing-arm page, firmware/ARM.md section 6.
    bool armSupported() const;
    QByteArray armLoad() const;
    QByteArray armConfig() const;
    qint64 armCurrent() const;
    bool armLoadPending() const;
    bool armConfigPending() const;
    void calibrateArm();
    void fitArmPage();
    void moveArm();
    void swingArm();
    void measureBacklash();
    void startArmMotion(const QByteArray &command);
    void startArmSequence(const QList<QByteArray> &steps);
    void continueArmSequence();
    void cancelArmSequence();
    void updateArmDisplay();
    void buildUi();
    void reflowLayout();
    void updateOutputDisplay();
    void downloadProfile();
    void refreshPorts();
    void updateTransport();
    void updateChannelVisibility();
    bool canSelected() const;
    void updateAvailability();
    void receiveInfo(const JointProtocol::Fields &fields);
    void receiveTelemetry(const JointProtocol::Fields &fields);
    void receiveParameters(const JointProtocol::Fields &fields);
    void send(const QByteArray &command);
    void sendMotion();
    JointProtocol::Fields editedParameters() const;
    void applyParameters(bool save);
    void continueParameterWrite();
    void cancelParameterWrite(const QString &reason);
    void importParameters();
    void exportParameters();
    void runConnectionRepair();
    void saveConnectionSettings();
    void updateLinkDetails();
    void exportCommunicationLog();
    void flashFirmware();
    void flashFinished(bool ok,const QString &message);
    void appendLog(const QString &line);
    qint64 number(const QString &key,qint64 fallback=0) const;
    bool savedModelPending() const;
    bool stopped() const;
    bool controllable() const;
    DeviceSession m_session;
    JointProtocol::Fields m_state;
    JointProtocol::Fields m_lastParameters;
    QMap<QString,QLabel*> m_values;
    QMap<QString,QSpinBox*> m_parameters;
    QList<QPushButton*> m_writeButtons;
    QComboBox *m_ports=nullptr,*m_transport=nullptr,*m_motor=nullptr;
    QComboBox *m_canChannel=nullptr;
    QComboBox *m_positionType=nullptr,*m_performance=nullptr,*m_speedWindow=nullptr,*m_speedSource=nullptr,*m_speedDirection=nullptr;
    QCheckBox *m_limitEnabled=nullptr;
    QDoubleSpinBox *m_displayGear=nullptr;
    QPushButton *m_downloadProfile=nullptr,*m_applyModel=nullptr;
    QTabWidget *m_parameterTabs=nullptr;
    QWidget *m_motorPage=nullptr;
    bool m_autoModelSent=false;        // the model saved on the board was confirmed since the last reset
    int m_layoutMode=-1;
    bool m_profileDownload=false;
    QLabel *m_endpointLabel=nullptr,*m_baud=nullptr,*m_channelLabel=nullptr;
    QSpinBox *m_address=nullptr,*m_speed=nullptr,*m_position=nullptr;
    QPushButton *m_connect=nullptr,*m_refresh=nullptr,*m_read=nullptr,*m_send=nullptr,*m_stop=nullptr;
    QPushButton *m_zero=nullptr,*m_home=nullptr,*m_hold=nullptr,*m_reset=nullptr;
    QPushButton *m_applyParameters=nullptr,*m_saveParameters=nullptr,*m_loadParameters=nullptr,*m_defaultParameters=nullptr;
    QPushButton *m_importParameters=nullptr,*m_exportParameters=nullptr,*m_repair=nullptr;
    QTabWidget *m_controlTabs=nullptr;
    QPlainTextEdit *m_log=nullptr;
    AngleGauge *m_gauge=nullptr;
    TrendPlot *m_positionPlot=nullptr,*m_speedPlot=nullptr,*m_currentPlot=nullptr;
    QLabel *m_linkStatus=nullptr,*m_message=nullptr,*m_motorState=nullptr;
    bool m_preview=false;
    quint32 m_lastDeviceMs=0;
    double m_plotTime=0;
    bool m_haveDeviceTime=false;
    quint32 m_lastMotionLogMs=0;
    bool m_haveMotionLog=false;
    QString m_commandResult;
    bool m_connecting=false;
    int m_selectedTransport=-1;
    QElapsedTimer m_receiveClock;
    qint64 m_lastReceive=-1,m_rateStart=0;
    int m_rateSamples=0;
    double m_receiveRate=0;
    bool m_checkCommunicationPending=false;
    QList<JointParameters::WriteStep> m_parameterWrites;
    JointProtocol::Fields m_parameterTarget;
    int m_parameterWriteIndex=-1,m_importedMotor=0;
    bool m_parameterWriteAck=false,m_parameterSaveRequested=false;
    JointProtocol::Fields m_info;
    QWidget *m_armPage=nullptr,*m_backlashPage=nullptr,*m_motionNote=nullptr;
    QDoubleSpinBox *m_armMass=nullptr,*m_armTarget=nullptr,*m_armSwingA=nullptr,*m_armSwingB=nullptr;
    QSpinBox *m_armDistance=nullptr,*m_armSpeed=nullptr,*m_armDump=nullptr;
    QPushButton *m_armCalibrate=nullptr,*m_armMove=nullptr,*m_armSwing=nullptr,*m_armHold=nullptr;
    QProgressBar *m_armProgress=nullptr,*m_backlashProgress=nullptr;
    QPushButton *m_backlashStart=nullptr;
    QTimer *m_armTimer=nullptr;
    QList<QByteArray> m_armSteps;      // commands still to send, in order
    QElapsedTimer m_armReadyWait;      // a motion step waiting for READY=1
    QByteArray m_armStep;              // sent, waiting for its result
    QByteArray m_armLoadSent,m_armConfigSent; // last acknowledged, for firmware without the PARAMS fields
    bool m_armAutoLoad=false;          // the connect-time ARMLOAD has been considered
    FirmwareFlasher *m_flasher=nullptr;
    QPushButton *m_flash=nullptr;
    bool m_reconnectAfterFlash=false;
    int m_reconfirmModel=0;            // MOTOR n to send again after a flash (it was confirmed before)
    QString m_reconfirmUid;            // ... only to this device
    int m_flashRun=0;                  // the reconnect after an older flash does nothing
    QString m_flashResult;             // shown again after the reconnect, until the next command
    bool m_reconfirming=false;         // a MOTOR n the console sent by itself is pending
    qint64 m_reconfirmUntil=0;        // m_receiveClock ms
    std::function<bool(const QString &)> m_confirm;
};
