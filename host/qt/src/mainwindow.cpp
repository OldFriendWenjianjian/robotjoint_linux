#include "mainwindow.h"
#include "firmwareflasher.h"
#include "telemetrywidgets.h"
#include "slcanbus.h"
#include "uiscale.h"
#include "ui_mainwindow.h"
#include <QDoubleSpinBox>
#include <QResizeEvent>
#include <QApplication>
#include <QAbstractItemView>
#include <QCloseEvent>
#include <QCheckBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QSaveFile>
#include <QComboBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QKeyEvent>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QLineEdit>
#include <QScrollArea>
#include <QScreen>
#include <QSerialPortInfo>
#include <QSettings>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QSplitter>
#include <QStatusBar>
#include <QRegularExpression>
#include <QStandardPaths>
#include <QDateTime>
#include <QTabWidget>
#include <QTime>
#include <QTimer>
#include <QVBoxLayout>
#include <cmath>
#ifdef Q_OS_UNIX
#include <grp.h>
#include <pwd.h>
#include <unistd.h>
#include <cstring>
#endif

using UiScale::px;

namespace {
constexpr int ChannelCountRole=Qt::UserRole+1;
QString armRefusal(const QString &reply)
{
    const QList<QPair<QString,QString>> known={{QStringLiteral("ERR ARM NOT CALIBRATED"),QStringLiteral("摆臂未校准")},
        {QStringLiteral("ERR ARM CURRENT"),QStringLiteral("电流余量不足")},{QStringLiteral("ERR ARM LOAD"),QStringLiteral("重物太轻")},
        {QStringLiteral("ERR CAN OWNS CONTROL"),QStringLiteral("CAN 控制中")}};
    for(const auto &entry:known) if(reply.startsWith(entry.first)) return entry.second;
    return reply;
}
}

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent),m_session(this)
{
    setWindowTitle(QStringLiteral("华研科技 · 关节控制台"));
    const auto available=screen()->availableGeometry().size();
    m_receiveClock.start();
    buildUi();
    // A wheel turn over a number or list field scrolls the page; it never edits the value.
    for(auto *field:findChildren<QWidget*>())
        if(qobject_cast<QAbstractSpinBox*>(field)||qobject_cast<QComboBox*>(field)) {
            field->setFocusPolicy(Qt::StrongFocus);
            field->installEventFilter(this);
        }
    resize(qMin(1060,qRound(available.width()*0.90)),qMin(720,qRound(available.height()*0.90)));
    connect(&m_session,&DeviceSession::opened,this,[this](bool open){
        m_connecting=false; m_autoModelSent=false;
        m_connect->setText(open?QStringLiteral("断开连接"):QStringLiteral("连接设备"));
        m_linkStatus->setText(open?QStringLiteral("正在连接…"):QStringLiteral("未连接"));
        if (!open) {
            m_lastReceive=-1;m_rateSamples=0;m_receiveRate=0;m_checkCommunicationPending=false;
            cancelParameterWrite(QStringLiteral("连接已断开；参数写入未完成，重新连接后请先读取。"));
            m_lastParameters.clear(); m_importedMotor=0; m_motor->setCurrentIndex(-1);
            m_state.clear(); m_haveDeviceTime=false; m_haveMotionLog=false;
            updateOutputDisplay();
            m_positionPlot->setLive(false); m_speedPlot->setLive(false); m_currentPlot->setLive(false);
            for (const auto &key:{"bus","mos","mode","fault","angle","counts","position","speed","iq","output","fw","rsapi","canapi","uid","hw","model","encoder","poles","offset"})
                m_values[key]->setText(QStringLiteral("—"));
            m_motorState->setText(QStringLiteral("电机状态未知 · 未连接"));
            for(const auto &key:{"userEncoder","encoderDirection","encoder2","deviceNode","deviceCanNode","deviceBaud","deviceCanBaud", "busProtection","mosProtection","motorProtection","busCurrentProtection","electricalOffset","uOffset","vOffset"})
                m_values[key]->setText(QStringLiteral("—"));
            m_values["parameterStore"]->setText(QStringLiteral("未读取保存状态"));
            m_values["positionStore"]->clear(); m_values["positionStore"]->hide();
            m_info.clear(); cancelArmSequence(); m_armAutoLoad=false; m_armLoadSent.clear(); m_armConfigSent.clear();
            m_flashResult.clear(); m_reconfirming=false;
            updateArmDisplay();
        }
        updateAvailability();
        updateLinkDetails();
    });
    connect(&m_session,&DeviceSession::readyChanged,this,[this](bool ready){
        if (ready) {
            m_linkStatus->setText(QStringLiteral("已连接"));
            QSettings settings;
            settings.setValue("connection/type",m_transport->currentData());
            settings.setValue(canSelected()?"connection/canDevice":"connection/port",m_ports->currentData());
            settings.setValue("connection/address",m_address->value());
            settings.setValue("connection/channel",m_canChannel->currentIndex());
            saveConnectionSettings();
        }
        updateAvailability();
    });
    m_flasher=new FirmwareFlasher(this);
    connect(m_flasher,&FirmwareFlasher::progress,this,[this](int percent){
        m_flash->setText(QStringLiteral("烧写中 %1%").arg(percent));
    });
    connect(m_flasher,&FirmwareFlasher::outputLine,this,[this](const QString &line){appendLog(QStringLiteral("J-Link  ")+line);});
    connect(m_flasher,&FirmwareFlasher::finished,this,&MainWindow::flashFinished);
    connect(m_flash,&QPushButton::clicked,this,&MainWindow::flashFirmware);
    connect(&m_session,&DeviceSession::busyChanged,this,[this]{updateAvailability();});
    connect(&m_session,&DeviceSession::infoReceived,this,&MainWindow::receiveInfo);
    connect(&m_session,&DeviceSession::telemetryReceived,this,&MainWindow::receiveTelemetry);
    connect(&m_session,&DeviceSession::parametersReceived,this,&MainWindow::receiveParameters);
    connect(&m_session,&DeviceSession::logMessage,this,&MainWindow::appendLog);
    connect(&m_session,&DeviceSession::linkError,this,[this](const QString &s){
        cancelParameterWrite(s);
        m_checkCommunicationPending=false;
        m_connecting=false; m_message->setText(s); updateAvailability();
    });
    connect(&m_session,&DeviceSession::reconnecting,this,[this](int attempt,int total){
        if(attempt>0) m_message->setText(QStringLiteral("重连中 %1/%2").arg(attempt).arg(total));
        else if(m_message->text().startsWith(QStringLiteral("重连中"))) m_message->clear();
    });
    connect(&m_session,&DeviceSession::commandFinished,this,[this](const QString &command,bool ok,const QString &reply){
        const bool reconfirmed=m_reconfirming&&command.startsWith(QStringLiteral("MOTOR "));
        m_reconfirming=false;
        if(!reconfirmed) m_flashResult.clear();
        if(m_parameterWriteIndex>=0) {
            if(m_parameterWriteIndex>=m_parameterWrites.size() || command.toLatin1()!=m_parameterWrites[m_parameterWriteIndex].command || !ok) {
                cancelParameterWrite(QStringLiteral("参数写入中止：%1。已写入项可能已生效，请重新读取。" ).arg(reply));
                return;
            }
            else { m_parameterWriteAck=true; return; }
        }
        if(reconfirmed&&ok) {
            // Sent by the console itself: the status line keeps what it said.
            m_commandResult=m_flashResult;
            if(!m_flashResult.isEmpty()) m_message->setText(m_flashResult);
            updateAvailability(); return;
        }
        const bool arm=command.startsWith(QStringLiteral("ARM"));
        if(arm&&ok&&command.startsWith(QStringLiteral("ARMLOAD "))) m_armLoadSent=command.toLatin1();
        if(arm&&ok&&command.startsWith(QStringLiteral("ARMCFG "))) m_armConfigSent=command.toLatin1();
        if(!m_armStep.isEmpty()&&command.toLatin1()==m_armStep) {
            // The flash save after ARMLOAD/ARMCFG may start after its readback: a motion step
            // refused as not ready is tried again (2 s in all, waiting for READY=1).
            if(!ok&&reply.startsWith(QStringLiteral("ERR NOT READY"))&&m_armReadyWait.isValid()&&
               m_armReadyWait.elapsed()<2000) {
                m_armSteps.prepend(m_armStep); m_armStep.clear(); m_armTimer->start(50); updateAvailability(); return;
            }
            m_armReadyWait.invalidate();
            m_armStep.clear();
            if(ok&&!m_armSteps.isEmpty()) m_armTimer->start(0); else m_armSteps.clear();
        }
        m_commandResult=ok?(command.startsWith(QStringLiteral("ARMLOAD "))?QStringLiteral("重物参数已写入"):QStringLiteral("操作已确认")):
            (reply.startsWith("ERR")?(arm?QStringLiteral("设备拒绝操作：%1").arg(armRefusal(reply)):
                                      reply.contains(QStringLiteral("MOTOR SELECTION"))?QStringLiteral("设备拒绝操作：电机型号未确认"):
                                          QStringLiteral("设备拒绝操作，请检查运行状态和参数")):
                                    QStringLiteral("操作结果未确认，请检查连接"));
        m_message->setText(m_commandResult);
        updateAvailability();
    });
    connect(&m_session,&DeviceSession::countersChanged,this,[this](quint64 timeouts,quint64 crc){
        m_values["timeouts"]->setText(QStringLiteral("超时 %1    帧错误 %2").arg(timeouts).arg(crc));
    });
    auto *freshness=new QTimer(this); freshness->setInterval(200);
    connect(freshness,&QTimer::timeout,this,[this]{updateAvailability();updateLinkDetails();}); freshness->start();
    auto *portRefresh=new QTimer(this); portRefresh->setInterval(1500);
    connect(portRefresh,&QTimer::timeout,this,[this]{
        if(!m_preview&&!m_session.isOpen()&&!m_connecting&&!m_ports->view()->isVisible()) refreshPorts();
    }); portRefresh->start();
    updateTransport(); updateAvailability();
}
void MainWindow::buildUi()
{
    Ui::MainWindow ui;
    ui.setupUi(this);
    // Designer may leave section layouts without a containing widget.
    // Wrap them at runtime so the responsive grid can move each whole section.
    const QList<QPair<QString,QString>> sections={{"angleCardLayout","angleCard"},
        {"positionCardLayout","positionCard"},{"speedCardLayout","speedCard"},
        {"currentCardLayout","currentCard"},{"parameterLayout","parameterPanel"},
        {"controlLayout","controlPanel"},{"deviceInfoLayout","deviceInfo"}};
    for(const auto &section:sections) {
        if(findChild<QWidget*>(section.second))continue;
        auto *layout=findChild<QLayout*>(section.first);
        auto *parent=layout?qobject_cast<QGridLayout*>(layout->parent()):nullptr;
        if(!parent)continue;
        const int index=parent->indexOf(layout);int row=0,column=0,rowSpan=1,columnSpan=1;
        parent->getItemPosition(index,&row,&column,&rowSpan,&columnSpan);
        parent->takeAt(index);
        auto *wrapper=new QWidget(parent->parentWidget());wrapper->setObjectName(section.second);
        layout->setParent(nullptr);wrapper->setLayout(layout);
        parent->addWidget(wrapper,row,column,rowSpan,columnSpan);
    }
    for(auto *label:findChildren<QLabel*>())
        if(label->property("role")=="value")m_values.insert(label->objectName(),label);
    for(const auto &key:JointParameters::writableKeys()) {
        if(auto *spin=findChild<QSpinBox*>(key))m_parameters.insert(key,spin);
    }
    m_transport=ui.transport;m_ports=ui.ports;m_address=ui.address;m_canChannel=ui.canChannel;
    m_endpointLabel=ui.endpointLabel;m_channelLabel=ui.channelLabel;m_baud=ui.baud;
    m_refresh=ui.refreshPorts;m_connect=ui.connectDevice;m_repair=ui.connectionRepair;
    m_motor=ui.motorModel;m_performance=ui.PERF;m_speedWindow=ui.SWIN;m_limitEnabled=ui.PLIM;
    m_read=ui.readParameters;m_applyParameters=ui.applyParameters;m_saveParameters=ui.saveParameters;
    m_loadParameters=ui.loadParameters;m_defaultParameters=ui.defaultParameters;
    m_importParameters=ui.importParameters;m_exportParameters=ui.exportParameters;
    m_downloadProfile=ui.downloadProfile; m_applyModel=ui.applyModel;
    m_parameterTabs=ui.parameterTabs; m_motorPage=ui.motorParametersScroll;
    m_flash=ui.flashFirmware;
    auto *positionNote=findChild<QLabel*>("positionNote");
    if(!positionNote) {
        positionNote=new QLabel(this);
        positionNote->setObjectName("positionNote");positionNote->setWordWrap(true);
        positionNote->setProperty("role","note");ui.positionCardLayout->addWidget(positionNote);
    }
    m_values["positionStore"]=positionNote; positionNote->clear(); positionNote->hide();
    m_speedSource=ui.speedSource;m_speedDirection=ui.speedDirection;
    m_controlTabs=ui.controlTabs;m_speed=ui.targetSpeed;m_position=ui.targetPosition;m_positionType=ui.positionMode;
    m_send=ui.sendMotion;m_reset=ui.resetFault;m_home=ui.homePosition;m_zero=ui.zeroPosition;m_hold=ui.holdPosition;
    m_motorState=ui.motorState;m_stop=ui.stopMotor;m_message=ui.message;m_linkStatus=ui.linkStatus;m_log=ui.communicationLog;
    m_displayGear=ui.displayGear;
    m_armPage=ui.armControlScroll; m_backlashPage=ui.backlashScroll;
    // The arm pages are as tall as their rows (they wrap in a narrow column): no scroll bar inside the scrolling page.
    for(auto *page:{ui.armControlScroll,ui.backlashScroll}) {
        page->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        page->viewport()->installEventFilter(this);
    }m_motionNote=ui.motionNote;m_armMass=ui.armLoadMass;m_armDistance=ui.armLoadDistance;
    m_armSpeed=ui.armSpeed;m_armTarget=ui.armTarget;m_armCalibrate=ui.armCalibrate;m_armMove=ui.armMove;m_armHold=ui.armHold;
    m_armSwingA=ui.armSwingA;m_armSwingB=ui.armSwingB;m_armSwing=ui.armSwing;m_armDump=ui.armDump;
    m_armProgress=ui.armCalibrationProgress; m_backlashProgress=ui.backlashProgress; m_backlashStart=ui.backlashStart;
    m_writeButtons={ui.applyModel,ui.saveCalibration,ui.loadCalibration};
    ui.applicationVersion->setText(QCoreApplication::applicationVersion());
    QSettings settings;
    for(int i=0;i<3;++i)m_transport->setItemData(i,i);
    for(int i=0;i<4;++i)m_motor->setItemData(i,i+1);
    // Blank until the device runs a model: an unconfirmed default must not look chosen.
    m_motor->setCurrentIndex(-1);
    m_transport->setCurrentIndex(qBound(0,settings.value("connection/type",2).toInt(),2));
    m_address->setValue(settings.value("connection/address",1).toInt());
    m_canChannel->setCurrentIndex(qBound(0,settings.value("connection/channel",0).toInt(),1));
    m_speedWindow->setCurrentIndex(1);
    m_displayGear->setValue(qBound(0.001,settings.value("display/gear",6.0).toDouble(),100000.0));
    m_armMass->setValue(qBound(0,settings.value("arm/grams",0).toInt(),int(JointProtocol::Arm::LoadGramsLimit))/1000.0);
    m_armDistance->setValue(settings.value("arm/millimeters",0).toInt());
    m_armSpeed->setValue(settings.value("arm/speed",180).toInt());
    m_armSwingA->setValue(settings.value("arm/swingA",-30.0).toDouble()); m_armSwingB->setValue(settings.value("arm/swingB",30.0).toDouble());
    m_armDump->setValue(settings.value("arm/dump",0).toInt());
    m_ports->setMinimumContentsLength(12);
    m_ports->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    m_transport->setToolTip(QStringLiteral("CAN：CANable2；RS485：USB转RS485；串口：H1，3.3 V TTL。"));
    m_displayGear->setToolTip(QStringLiteral("电机轴转数 : 输出轴转数。用于输出轴位置及转速换算，随时可改。"));
    connect(m_displayGear,&QDoubleSpinBox::valueChanged,this,[this](double ratio){
        QSettings().setValue("display/gear",ratio);
        updateOutputDisplay();
    });
    for(const auto &name:{"dialPreview","positionPlotPreview","speedPlotPreview","currentPlotPreview"})
        if(auto *preview=findChild<QWidget*>(name))preview->hide();
    m_gauge=new AngleGauge(ui.angleCardCanvasLayout->parentWidget());ui.angleCardCanvasLayout->addWidget(m_gauge);
    m_gauge->setObjectName("shaftAngleGauge");
    m_positionPlot=new TrendPlot(QStringLiteral("电机累计位置"),QStringLiteral("°"),QColor("#2676d9"),ui.positionCardCanvasLayout->parentWidget());
    ui.positionCardCanvasLayout->addWidget(m_positionPlot);
    m_speedPlot=new TrendPlot(QStringLiteral("旋转速度"),QStringLiteral("rpm"),QColor("#087e76"),ui.speedCardCanvasLayout->parentWidget());
    ui.speedCardCanvasLayout->addWidget(m_speedPlot);
    m_currentPlot=new TrendPlot(QStringLiteral("Q轴电流"),QStringLiteral("A"),QColor("#8451bb"),ui.currentCardCanvasLayout->parentWidget());
    ui.currentCardCanvasLayout->addWidget(m_currentPlot);
    connect(m_refresh,&QPushButton::clicked,this,&MainWindow::refreshPorts);
    connect(m_transport,&QComboBox::currentIndexChanged,this,&MainWindow::updateTransport);
    connect(m_ports,&QComboBox::currentIndexChanged,this,&MainWindow::updateChannelVisibility);
    connect(m_connect,&QPushButton::clicked,this,[this]{
        if(m_session.isOpen()||m_connecting){m_reconfirmModel=0;m_session.disconnectPort();m_connecting=false;updateAvailability();return;}
        if(!m_ports->currentData().isValid()||m_ports->currentData().toString().isEmpty()){
            m_message->setText(QStringLiteral("未找到适配器，请接入后刷新。"));return;
        }
        m_preview=false;m_haveDeviceTime=false;m_plotTime=0;m_commandResult.clear();
        m_positionPlot->clear();m_speedPlot->clear();m_currentPlot->clear();
        m_message->setText(QStringLiteral("正在读取设备信息…"));m_connecting=true;updateAvailability();
        if(canSelected())m_session.openCan(m_ports->currentData().toString(),m_address->value());
        else m_session.openPort(m_ports->currentData().toString(),115200,
            static_cast<DeviceSession::Transport>(m_transport->currentData().toInt()),quint8(m_address->value()));
    });
    connect(m_repair,&QPushButton::clicked,this,&MainWindow::runConnectionRepair);
    m_repair->setToolTip(QStringLiteral("列出 USB 串口 / CAN 适配器、驱动及读写权限。"));
    connect(ui.checkCommunication,&QPushButton::clicked,this,[this]{
        if(!m_session.fresh()||m_session.busy()||m_parameterWriteIndex>=0)return;
        m_checkCommunicationPending=true;m_message->setText(QStringLiteral("正在核对通信与参数…"));
        m_session.requestParameters();
    });
    connect(ui.exportCommunicationLog,&QPushButton::clicked,this,&MainWindow::exportCommunicationLog);
    connect(m_limitEnabled,&QCheckBox::toggled,this,[this]{updateAvailability();});
    connect(ui.applyModel,&QPushButton::clicked,this,[this]{m_importedMotor=0;send("MOTOR "+QByteArray::number(m_motor->currentData().toInt()));});
    connect(m_downloadProfile,&QPushButton::clicked,this,&MainWindow::downloadProfile);
    connect(m_read,&QPushButton::clicked,this,[this]{m_importedMotor=0;m_session.requestParameters();});
    connect(m_applyParameters,&QPushButton::clicked,this,[this]{applyParameters(false);});
    connect(m_saveParameters,&QPushButton::clicked,this,[this]{applyParameters(true);});
    connect(m_loadParameters,&QPushButton::clicked,this,[this]{send("PARAMLOAD");});
    connect(m_defaultParameters,&QPushButton::clicked,this,[this]{
        if(QMessageBox::question(this,QStringLiteral("恢复默认参数"),QStringLiteral("恢复当前型号的运行参数。型号和校准保留；须另行保存才会掉电保留。"))==QMessageBox::Yes)send("PARAMDEFAULT");
    });
    connect(m_importParameters,&QPushButton::clicked,this,&MainWindow::importParameters);
    connect(m_exportParameters,&QPushButton::clicked,this,&MainWindow::exportParameters);
    connect(m_send,&QPushButton::clicked,this,&MainWindow::sendMotion);
    connect(m_speedSource,&QComboBox::currentIndexChanged,this,[this]{updateAvailability();});
    connect(m_controlTabs,&QTabWidget::currentChanged,this,[this]{
        // The arm pages have their own buttons; the shared one does not apply there.
        const bool arm=m_controlTabs->currentWidget()==m_armPage||m_controlTabs->currentWidget()==m_backlashPage;
        m_send->setVisible(!arm);m_motionNote->setVisible(!arm);
        fitArmPage();
        updateAvailability();
    });
    const auto saveLoad=[this]{
        QSettings settings;
        settings.setValue("arm/grams",qRound(m_armMass->value()*1000)); settings.setValue("arm/millimeters",m_armDistance->value());
    };
    connect(m_armMass,&QDoubleSpinBox::valueChanged,this,saveLoad);
    connect(m_armDistance,&QSpinBox::valueChanged,this,saveLoad);
    connect(m_armSpeed,&QSpinBox::valueChanged,this,[](int speed){QSettings().setValue("arm/speed",speed);});
    connect(m_armSwingA,&QDoubleSpinBox::valueChanged,this,[this](double a){QSettings().setValue("arm/swingA",a);updateAvailability();});
    connect(m_armSwingB,&QDoubleSpinBox::valueChanged,this,[this](double b){QSettings().setValue("arm/swingB",b);updateAvailability();});
    // Its own textChanged waits for Enter too (no keyboard tracking): the editor's does not.
    for(auto *box:{m_armSwingA,m_armSwingB}) connect(box->findChild<QLineEdit*>(),&QLineEdit::textChanged,this,[this]{updateAvailability();});
    connect(m_armDump,&QSpinBox::valueChanged,this,[](int watts){QSettings().setValue("arm/dump",watts);});
    connect(m_armCalibrate,&QPushButton::clicked,this,&MainWindow::calibrateArm);
    connect(m_armMove,&QPushButton::clicked,this,&MainWindow::moveArm);
    connect(m_armSwing,&QPushButton::clicked,this,&MainWindow::swingArm);
    connect(m_backlashStart,&QPushButton::clicked,this,&MainWindow::measureBacklash);
    connect(m_armHold,&QPushButton::clicked,this,[this]{if(m_armHold->isEnabled())startArmSequence({"ARMHOLD"});});
    m_armTarget->installEventFilter(this);
    m_armTimer=new QTimer(this);m_armTimer->setSingleShot(true);
    connect(m_armTimer,&QTimer::timeout,this,&MainWindow::continueArmSequence);
    updateArmDisplay();
    m_controlTabs->setTabVisible(0,false);m_controlTabs->setCurrentIndex(1);
    connect(m_position,&QSpinBox::valueChanged,this,[label=ui.positionDegrees](int n){label->setText(QStringLiteral("%1° · 电机轴").arg(n*360.0/16384.0,0,'f',3));});
    connect(m_reset,&QPushButton::clicked,this,[this]{send("RESET");});
    connect(m_home,&QPushButton::clicked,this,[this]{
        m_positionType->setCurrentIndex(0);m_position->setValue(0);send("POSITION 0");
    });
    connect(m_zero,&QPushButton::clicked,this,[this]{send("ZEROPOS");});
    connect(m_hold,&QPushButton::clicked,this,[this]{send("HOLD");});
    connect(ui.saveCalibration,&QPushButton::clicked,this,[this]{send("CALSAVE");});
    connect(ui.loadCalibration,&QPushButton::clicked,this,[this]{send("CALLOAD");});
    connect(m_stop,&QPushButton::clicked,this,[this]{
        if(!m_session.isOpen()&&!m_connecting){m_message->setText(QStringLiteral("未连接设备"));return;}
        cancelParameterWrite(QStringLiteral("参数写入已取消；请读取实际状态。"));cancelArmSequence();m_session.emergencyStop();
    });
    m_log->hide();connect(ui.toggleLog,&QPushButton::toggled,m_log,&QWidget::setVisible);
    reflowLayout();
}
void MainWindow::resizeEvent(QResizeEvent *event)
{
    QMainWindow::resizeEvent(event);
    QTimer::singleShot(0,this,&MainWindow::reflowLayout);
}
void MainWindow::reflowLayout()
{
    auto *scroll=findChild<QScrollArea*>("mainScroll");
    if(!scroll)return;
    const int w=scroll->viewport()->width();
    const int mode=w>=980?0:w>=720?1:2;
    const int columns=w>=820?4:mode==1?2:1;
    const int layoutMode=mode*10+columns;
    if(layoutMode==m_layoutMode)return;
    m_layoutMode=layoutMode;
    auto *charts=findChild<QGridLayout*>("chartGrid");
    auto *panels=findChild<QGridLayout*>("bodyGrid");
    auto *connection=findChild<QGridLayout*>("connectionLayout");
    if(!charts||!panels||!connection)return;
    for(int i=0;i<4;++i){charts->setColumnStretch(i,i<columns?(i==0&&columns==4?2:1):0);}
    const QStringList names={"angleCard","positionCard","speedCard","currentCard"};
    for(int i=0;i<4;++i){auto *widget=findChild<QWidget*>(names[i]);charts->removeWidget(widget);charts->addWidget(widget,i/columns,i%columns);}
    for(const auto &name:{"parameterPanel","controlPanel","commandPanel"})panels->removeWidget(findChild<QWidget*>(name));
    for(int i=0;i<3;++i)panels->setColumnStretch(i,0);
    if(mode==0){panels->addWidget(findChild<QWidget*>("parameterPanel"),0,0);panels->addWidget(findChild<QWidget*>("controlPanel"),0,1);panels->addWidget(findChild<QWidget*>("commandPanel"),0,2);panels->setColumnStretch(0,6);panels->setColumnStretch(1,4);panels->setColumnStretch(2,3);}
    else if(mode==1){panels->addWidget(findChild<QWidget*>("parameterPanel"),0,0,1,2);panels->addWidget(findChild<QWidget*>("controlPanel"),1,0);panels->addWidget(findChild<QWidget*>("commandPanel"),1,1);panels->setColumnStretch(0,1);panels->setColumnStretch(1,1);}
    else {int row=0;for(const auto &name:{"parameterPanel","controlPanel","commandPanel"})panels->addWidget(findChild<QWidget*>(name),row++,0);panels->setColumnStretch(0,1);}
    auto *info=findChild<QWidget*>("deviceInfo");connection->removeWidget(info);connection->addWidget(info,mode==0?0:1,mode==0?1:0);
    connection->setColumnStretch(0,mode==0?6:1);connection->setColumnStretch(1,mode==0?5:0);
}
void MainWindow::refreshPorts()
{
    if(m_session.isOpen()||m_connecting||m_preview) return;
    const bool can=canSelected();
    auto previous=m_ports->currentData().toString();
    if(previous.isEmpty()) previous=QSettings().value(QStringLiteral("connection/transports/%1/endpoint").arg(m_selectedTransport),
        m_selectedTransport==int(DeviceSession::Transport::TextUart)?QSettings().value("connection/port"):QVariant()).toString();
    struct Entry { QString port,text,tip; int channels; };
    QList<Entry> entries;
    if(can) {
        for(const auto &adapter:SlcanBus::adapters())
            entries.append({adapter.port,adapter.port+QStringLiteral("  ")+adapter.name,adapter.description,adapter.channels});
    } else {
        for(const auto &port:QSerialPortInfo::availablePorts())
            if(!SlcanBus::isAdapter(port)) entries.append({port.portName(),port.portName()+QStringLiteral("  ")+port.description(),port.description(),1});
    }
    QStringList ports; for(const auto &entry:entries) ports.append(entry.port);
    QStringList shown; for(int i=0;i<m_ports->count();++i) if(m_ports->itemData(i).isValid()) shown.append(m_ports->itemData(i).toString());
    if(ports==shown && m_ports->count()) return;
    {
        const QSignalBlocker blocker(m_ports); m_ports->clear();
        for(const auto &entry:entries) {
            m_ports->addItem(entry.text,entry.port);
            m_ports->setItemData(m_ports->count()-1,entry.tip,Qt::ToolTipRole);
            m_ports->setItemData(m_ports->count()-1,entry.channels,ChannelCountRole);
        }
        const int i=m_ports->findData(previous); if(i>=0) m_ports->setCurrentIndex(i);
        if(m_ports->count()==0) m_ports->addItem(can?QStringLiteral("未发现 CAN 适配器"):QStringLiteral("未发现串口"));
    }
    updateChannelVisibility(); updateAvailability();
}
void MainWindow::updateChannelVisibility()
{
    // Single-channel adapters (CANable2) have no channel choice.
    const bool multiChannel=canSelected()&&m_ports->currentData(ChannelCountRole).toInt()>1;
    m_canChannel->setVisible(multiChannel); m_channelLabel->setVisible(multiChannel);
}
bool MainWindow::canSelected() const
{ return m_transport->currentData().toInt()==int(DeviceSession::Transport::Can); }
void MainWindow::updateTransport()
{
    if(m_selectedTransport>=0)saveConnectionSettings();
    m_selectedTransport=m_transport->currentData().toInt();
    const bool can=canSelected();
    m_endpointLabel->setText(can?QStringLiteral("适配器"):QStringLiteral("端口"));
    m_baud->setText(can?QStringLiteral("500 kbit/s"):QStringLiteral("115200 · 8N1"));
    m_address->setMaximum(can?127:247);
    const auto group=QStringLiteral("connection/transports/%1/").arg(m_selectedTransport);
    m_address->setValue(QSettings().value(group+"node",1).toInt());
    if(can)m_canChannel->setCurrentIndex(qBound(0,QSettings().value(group+"channel",0).toInt(),1));
    m_ports->clear(); m_ports->addItem(can?QStringLiteral("未发现 CAN 适配器"):QStringLiteral("未发现串口"));
    refreshPorts(); updateChannelVisibility(); updateAvailability();updateLinkDetails();
}
void MainWindow::saveConnectionSettings()
{
    if(m_selectedTransport<0)return;
    QSettings settings;
    settings.setValue("connection/type",m_selectedTransport);
    const auto group=QStringLiteral("connection/transports/%1/").arg(m_selectedTransport);
    if(m_ports->currentData().isValid())settings.setValue(group+"endpoint",m_ports->currentData());
    settings.setValue(group+"node",m_address->value());
    if(m_selectedTransport==int(DeviceSession::Transport::Can))settings.setValue(group+"channel",m_canChannel->currentIndex());
}
void MainWindow::updateLinkDetails()
{
    auto *label=findChild<QLabel*>("linkDetails");if(!label)return;
    if(m_preview){label->setText(QStringLiteral("演示数据"));return;}
    if(!m_session.isOpen()) {
        label->setText(m_connecting?QStringLiteral("正在识别设备…"):QStringLiteral("未连接 · 不自动启动电机"));return;
    }
    const auto endpoint=m_ports->currentData().toString();
    const auto address=m_selectedTransport==int(DeviceSession::Transport::TextUart)?QString():QStringLiteral(" · 地址 %1").arg(m_address->value());
    const auto detail=m_lastReceive<0?QStringLiteral("等待设备数据"):
        m_receiveClock.elapsed()-m_lastReceive>=800?QStringLiteral("数据已过期"):
        QStringLiteral("%1 次/秒 · %2 ms前").arg(m_receiveRate,0,'f',1).arg(m_receiveClock.elapsed()-m_lastReceive);
    const auto text=endpoint+address+QStringLiteral(" · ")+detail;
    label->setToolTip(text);
    label->setText(label->fontMetrics().elidedText(text,Qt::ElideRight,qMax(1,label->contentsRect().width())));
}
qint64 MainWindow::number(const QString &key,qint64 fallback) const
{ qint64 v=0; return JointProtocol::integer(m_state,key,&v)?v:fallback; }
bool MainWindow::stopped() const
{ return m_state.value("ST")=="WAIT" && !number("EN",1) && !number("MOE",1) && !number("START",1); }
bool MainWindow::controllable() const
{
    return !m_preview && m_parameterWriteIndex<0 && m_armSteps.isEmpty() && m_armStep.isEmpty() &&
        m_session.fresh() && !m_session.busy() && !number("CANOWN",1);
}
void MainWindow::updateAvailability()
{
    if(!m_stop) return;
    const bool flashing=m_flasher&&m_flasher->running();
    const bool open=m_session.isOpen(),locked=open||m_connecting||flashing,control=controllable(),idle=control&&stopped()&&!number("FLT",1);
    const auto enabled=[this,open](QWidget *widget,bool value){
        auto *focus=QApplication::focusWidget();
        if(!value && focus && (focus==widget || widget->isAncestorOf(focus))) {
            // Disabling a focused control otherwise advances focus through the
            // scroll area and scrolls the page to a different control.
            auto *stable=static_cast<QWidget*>(open?m_stop:m_connect);
            if(stable!=widget && stable->isEnabled())stable->setFocus(Qt::OtherFocusReason);
        }
        widget->setEnabled(value);
    };
    enabled(m_ports,!locked&&!m_preview); enabled(m_refresh,!locked&&!m_preview); enabled(m_transport,!locked&&!m_preview);
    enabled(m_canChannel,!locked&&!m_preview);
    enabled(m_address,!locked&&!m_preview&&m_transport->currentData().toInt()!=int(DeviceSession::Transport::TextUart));
    m_connect->setText(m_connecting?QStringLiteral("取消连接"):open?QStringLiteral("断开连接"):QStringLiteral("连接设备"));
    enabled(m_connect,!m_preview&&!flashing&&(locked||m_ports->currentData().isValid()));
    enabled(m_flash,!m_preview&&!flashing&&!m_connecting&&m_parameterWriteIndex<0&&m_armSteps.isEmpty()&&m_armStep.isEmpty());
    const bool modelChosen=m_motor->currentIndex()>=0;
    for(auto *b:m_writeButtons) enabled(b,idle&&(b!=m_applyModel||modelChosen));
    for(auto *p:m_parameters) enabled(p,idle);
    enabled(m_speedWindow,idle); enabled(m_performance,idle); enabled(m_limitEnabled,idle);
    enabled(m_parameters["PMIN"],idle&&m_limitEnabled->isChecked()); enabled(m_parameters["PMAX"],idle&&m_limitEnabled->isChecked());
    enabled(m_motor,idle); enabled(m_read,m_session.fresh()&&!m_session.busy()); m_stop->setEnabled(true);
    enabled(m_read,m_read->isEnabled()&&m_parameterWriteIndex<0);
    const bool confirmed=idle&&number("MCONF")==1;
    const bool store=m_lastParameters.value("CFGAPI")=="1";
    enabled(m_applyParameters,confirmed);
    enabled(m_saveParameters,confirmed&&store);
    enabled(m_loadParameters,confirmed&&store&&m_lastParameters.value("NVPARAM")=="1");
    enabled(m_defaultParameters,confirmed&&store);
    enabled(m_downloadProfile,idle&&modelChosen&&m_lastParameters.value("PROFILEAPI")=="1");
    enabled(m_importParameters,!m_preview&&m_parameterWriteIndex<0&&!m_session.busy());
    enabled(m_exportParameters,!m_preview&&m_parameterWriteIndex<0&&!m_lastParameters.isEmpty()&&modelChosen);
    enabled(m_repair,!locked&&!m_preview);
    enabled(findChild<QPushButton*>("checkCommunication"),m_session.fresh()&&!m_session.busy()&&m_parameterWriteIndex<0&&!m_checkCommunicationPending);
    const bool positionKnown=!m_state.contains("POSAPI") || number("POSVALID")==1;
    // Encoder-free speed (IFSPEED) runs on its own: no encoder, position or calibration, and no
    // other motion may take it over (the firmware refuses both ways).
    // Shown until a connected device says it lacks it (older firmware).
    const bool encoderFreeSupported=m_preview||m_info.isEmpty()||JointProtocol::hasCapability(m_info,QStringLiteral("IFSPEED"));
    if(auto *form=findChild<QFormLayout*>("speedControlForm")) form->setRowVisible(m_speedSource,encoderFreeSupported);
    if(!encoderFreeSupported&&m_speedSource->currentIndex()!=0) m_speedSource->setCurrentIndex(0);
    const bool encoderFreeRunning=m_state.value("MODE")=="IFSPEED";
    const bool encoderFree=m_controlTabs->currentIndex()==1&&m_speedSource->currentIndex()==1;
    const bool motion=control && positionKnown && !number("PFAIL") && number("MCONF")==1 && !number("FLT",1) &&
        !encoderFreeRunning && ((stopped()&&number("READY")==1)||m_state.value("ST")=="RUN");
    const bool encoderFreeMotion=control && !number("PFAIL") && number("MCONF")==1 && !number("FLT",1) &&
        (stopped()||encoderFreeRunning);
    enabled(m_send,(encoderFree?encoderFreeMotion:motion)&&m_controlTabs->currentIndex()!=0);
    enabled(m_home,motion); enabled(m_hold,motion);
    // The device keeps a new zero only for a confirmed model.
    enabled(m_zero,idle&&number("MCONF")==1&&!number("PLIM",1)&&!number("PFAIL")); enabled(m_reset,control&&m_state.value("ST")=="FAULT");
    // Arm page (firmware/ARM.md): motion needs a calibrated (or predicted) arm. A braking arm can be
    // caught by a new move or hold; a failed calibration waiting at the bottom can simply be repeated.
    JointProtocol::ArmTelemetry arm;
    const bool armPage=armSupported()&&!m_preview,armKnown=armPage&&JointProtocol::armTelemetry(m_state,&arm);
    const bool armSafe=armPage&&control&&!number("FLT",1)&&!number("PFAIL");
    const bool armReady=armSafe&&number("MCONF")==1;
    const bool armStopped=stopped()&&number("READY")==1;
    const bool armBraking=armKnown&&arm.bridge==JointProtocol::Arm::Braking;
    const bool armMotion=armReady&&armKnown&&arm.calibrated&&(armStopped||(armBraking&&number("READY")==1)||
        arm.state==JointProtocol::Arm::Moving||arm.state==JointProtocol::Arm::Holding||arm.state==JointProtocol::Arm::Backlash);
    const bool armRetry=armKnown&&arm.state==JointProtocol::Arm::CalibrationFailed&&!armBraking;
    // ARMLOAD is accepted while the arm controller is off, ARMCFG at any time but during calibration.
    const bool armRunning=JointProtocol::armActive(m_state);
    enabled(m_armMass,armPage&&!armRunning); enabled(m_armDistance,armPage&&!armRunning);
    for(auto *box:{m_armSpeed,m_armDump}) enabled(box,armPage&&!(armKnown&&arm.state==JointProtocol::Arm::Calibrating));
    // After a reset the device waits for MOTOR n (and, if the position was lost, ZEROPOS): calibration
    // sends both itself once the user confirms the arm hangs straight down.
    const bool armRecover=armSafe&&stopped()&&
        (number("MCONF")==1?number("POSVALID",1)!=1&&!number("PLIM",1):savedModelPending()); // ZEROPOS needs PLIM=0
    enabled(m_armTarget,armPage); enabled(m_armSwingA,armPage); enabled(m_armSwingB,armPage);
    enabled(m_armCalibrate,(armReady&&(armStopped||armRetry))||armRecover);
    // The ends as typed (the boxes apply a typed value only on Enter or leaving them).
    const auto typed=[](QDoubleSpinBox *box){return box->valueFromText(box->cleanText());};
    enabled(m_armMove,armMotion); enabled(m_armSwing,armMotion&&typed(m_armSwingA)!=typed(m_armSwingB)); enabled(m_armHold,armMotion);
    // ARMBL (ARM.md 3.5): firmware that reports its result; any arm command ends a measurement under way.
    enabled(m_backlashStart,armMotion&&m_state.contains("ARMBL")&&arm.state!=JointProtocol::Arm::Backlash);
    if(open&&!m_session.fresh()&&m_session.ready()&&!m_state.isEmpty()) m_linkStatus->setText(QStringLiteral("等待实时数据…"));
}
void MainWindow::receiveInfo(const JointProtocol::Fields &f)
{
    bool ok=false; const auto version=f.value("FWVER").toUInt(&ok);
    m_values["fw"]->setText(ok?QStringLiteral("%1.%2").arg(version>>16).arg(version&65535):QStringLiteral("—"));
    m_values["rsapi"]->setText(f.value("RS485API",QStringLiteral("—"))); m_values["canapi"]->setText(f.value("CANAPI",QStringLiteral("—")));
    m_values["uid"]->setText(f.value("UID")); m_values["hw"]->setText(f.value("HW"));
    m_values["uid"]->setToolTip(QStringLiteral("设备唯一编号"));
    if(!m_preview) m_info=f;
}
void MainWindow::receiveTelemetry(const JointProtocol::Fields &f)
{
    const auto receivedAt=m_receiveClock.elapsed();
    if(m_lastReceive<0){m_rateStart=receivedAt;m_rateSamples=0;m_receiveRate=0;}
    else ++m_rateSamples;
    m_lastReceive=receivedAt;
    if(receivedAt-m_rateStart>=1000){m_receiveRate=m_rateSamples*1000.0/(receivedAt-m_rateStart);m_rateStart=receivedAt;m_rateSamples=0;}
    const auto previous=m_state;
    m_state=f;
    // Right after a flash (seconds, no power cycle: the same motor) the model that was
    // confirmed before is confirmed again; the device starts with its saved one.
    if(m_reconfirmModel&&m_session.fresh()&&!m_session.busy()&&stopped()) {
        const int model=m_reconfirmModel; m_reconfirmModel=0;
        if(!m_reconfirmUid.isEmpty()&&m_info.value("UID")==m_reconfirmUid&&
           m_receiveClock.elapsed()<m_reconfirmUntil&&number("MCONF")!=1&&!number("FLT",1))
            {send("MOTOR "+QByteArray::number(model)); m_reconfirming=m_session.busy();}
    }
    // The model saved on the board (PROFILE=1) is the motor of this joint: it is confirmed
    // after connecting and after every reset, once each time (a refusal is not repeated).
    if(number("MCONF")==1) m_autoModelSent=false;
    else if(!m_autoModelSent&&savedModelPending()&&controllable()&&stopped()&&!number("FLT",1)) {
        m_autoModelSent=true;
        send("MOTOR "+m_state.value("MTYPE").toLatin1()); m_reconfirming=m_session.busy();
    }
    // A reset while connected drops the confirmation: the box goes blank unless the saved model follows.
    if(previous.value("MCONF")=="1"&&number("MCONF")!=1&&!savedModelPending()) m_motor->setCurrentIndex(-1);
    const bool enc=number("ENC")==1,spdv=number("SPDV")==1;
    const auto position=number("POS")*360.0/16384.0;
    const auto rpm=number("SPDm")/1000.0,iq=number("IQ")/1000.0;
    m_values["bus"]->setText(QStringLiteral("%1 V").arg(number("BUSmV")/1000.0,0,'f',2));
    m_values["mos"]->setText(number("MOSOK")==1?QStringLiteral("%1 °C").arg(number("MOSmC")/1000.0,0,'f',1):QStringLiteral("无效"));
    const QMap<QString,QString> modes={{"OFF",QStringLiteral("失能")},{"SPEED",QStringLiteral("速度")},{"POSITION",QStringLiteral("位置")},{"DIRPROBE",QStringLiteral("方向校准")},{"CURRENT",QStringLiteral("对齐电流")},{"ARM",QStringLiteral("摆臂")},
        {"IFSPEED",QStringLiteral("无编码器速度")}};
    m_values["mode"]->setText(modes.value(f.value("MODE"),f.value("MODE")));
    m_values["fault"]->setText(JointProtocol::faultText(quint32(number("FLT"))));
    m_values["counts"]->setText(enc?QStringLiteral("%1 Count / 16384").arg(number("ANG")):QStringLiteral("—"));
    const bool positionKnown=enc&&(!f.contains("POSAPI")||number("POSVALID")==1);
    m_values["position"]->setText(positionKnown?QStringLiteral("%1°  |  %2 Count").arg(position,0,'f',3).arg(f.value("POS")):QStringLiteral("位置无效"));
    // Position starts at 0 at every power-up: the note only shows what blocks motion
    // (a supply dip; on older firmware with position memory, a failed restore).
    QString note;
    if(number("PFAIL")) note=QStringLiteral("检测到供电异常，已禁止启动，请重新上电");
    else if(number("NVPOS")==4) note=QStringLiteral("位置未恢复，请核对机械位置后清零");
    m_values["positionStore"]->setText(note);
    m_values["positionStore"]->setVisible(!note.isEmpty());
    m_values["speed"]->setText(spdv?QStringLiteral("%1 rpm").arg(rpm,0,'f',2):QStringLiteral("速度反馈无效"));
    m_values["iq"]->setText(QStringLiteral("%1 A").arg(iq,0,'f',3));
    updateOutputDisplay();
    const quint32 now=quint32(number("MS"));
    if(!m_haveDeviceTime) { m_plotTime=0; m_haveDeviceTime=true; }
    else {
        const quint32 delta=now-m_lastDeviceMs;
        if(delta>10000) { m_positionPlot->clear(); m_speedPlot->clear(); m_currentPlot->clear(); m_plotTime=0; }
        else m_plotTime+=delta/1000.0;
    }
    m_lastDeviceMs=now;
    const auto active=[](const JointProtocol::Fields &state){
        return state.value("EN")=="1" || state.value("MOE")=="1" || state.value("START")=="1";
    };
    bool transition=false;
    for(const auto &key:{"ST","MODE","EN","MOE","START","FLT","PTGT","SPDV","PFAIL","ARMST","ARMTGT","ARMSW"})
        transition=transition || previous.value(key)!=f.value(key);
    if(!m_preview && (transition || ((active(f)||active(previous)) &&
        (!m_haveMotionLog || quint32(now-m_lastMotionLogMs)>=200U)))) {
        QStringList values;
        for(const auto &key:{"MS","ST","MODE","EN","MOE","START","POS","PTGT","INPOS", "PVEL",
                "SPDm","SPDV","IQ","IQref","BUSmV","PWR","FLT","HAGE","ENC","POSVALID","NVPOS","PFAIL",
                "ARMST","ARMCALP","ARMANG","ARMTGT","ARMVEL","ARMSW"})
            if(f.contains(key))values.append(QString::fromLatin1(key)+"="+f.value(key));
        appendLog(QStringLiteral("状态  ")+values.join(' '));
        m_lastMotionLogMs=now;m_haveMotionLog=true;
    }
    m_positionPlot->setLive(positionKnown); m_speedPlot->setLive(spdv); m_currentPlot->setLive(true);
    if(positionKnown) m_positionPlot->appendSample(m_plotTime,position);
    if(spdv) m_speedPlot->appendSample(m_plotTime,rpm);
    m_currentPlot->appendSample(m_plotTime,iq);
    const QStringList models={"—","100-6","100-36","86-6","86-36"};
    m_values["model"]->setText(number("MCONF")==1?models.value(int(number("MTYPE")),"—")+QStringLiteral(" · 已确认"):
        savedModelPending()?models.value(int(number("MTYPE")),"—")+QStringLiteral(" · 待确认"):QStringLiteral("未确认"));
    m_speed->setRange(0,int(number("RMAX",2500)));
    {
        // AVMAX is capped by RMAX at the output shaft: rpm * 360 / 60 / GEAR degree/s.
        const QSignalBlocker blocker(m_armSpeed);
        m_armSpeed->setMaximum(int(qBound<qint64>(JointProtocol::Arm::SpeedMinimum,number("RMAX",2500)*6/qMax<qint64>(1,number("GEAR",6)),
            JointProtocol::Arm::SpeedLimit)));
    }
    updateArmDisplay();
    m_parameters["PVEL"]->setMaximum(int(number("RMAX",2500)));
    QString state;
    // ARMBR 1: after STOP or a fault the bridge lowers the arm slowly, then turns PWM off.
    const bool armBraking=number("ARMBR")==JointProtocol::Arm::Braking;
    if(number("FLT")) state=QStringLiteral("设备故障 · %1").arg(armBraking?QStringLiteral("刹车下放"):
        number("MOE")?QStringLiteral("电机已使能"):QStringLiteral("电机已失能"));
    else if(armBraking) state=QStringLiteral("刹车下放");
    else if(number("START")||(!stopped()&&f.value("ST")!="RUN")) state=QStringLiteral("启动 / 校准中");
    else if(stopped()&&number("BUSmV")<m_lastParameters.value("BUSUV","8000").toLongLong())state=QStringLiteral("电机电源未就绪 · 已失能");
    else state=number("MOE")?QStringLiteral("电机已使能"):QStringLiteral("电机已失能");
    if(number("CANOWN")) state+=QStringLiteral(" · CAN控制中");
    m_motorState->setText(state);
    if(!m_preview) m_linkStatus->setText(m_transport->currentText()+QStringLiteral(" · 已连接"));
    updateLinkDetails();
    updateAvailability();
    // Once per connection: bring the device to the load saved on this computer (ARMLOAD only with the arm off).
    if(!m_preview&&!m_armAutoLoad&&armSupported()&&controllable()&&!JointProtocol::armActive(m_state)) {
        m_armAutoLoad=true;
        if(QSettings().contains("arm/grams")&&armLoadPending()) startArmSequence({armLoad()});
    }
}
void MainWindow::updateOutputDisplay()
{
    if(!m_gauge)return;
    qint64 raw=0,counts=0,speed=0;
    const bool encoder=number("ENC")==1;
    const bool motorValid=encoder&&JointProtocol::integer(m_state,"ANG",&raw)&&raw>=0&&raw<16384;
    const bool positionValid=encoder&&(!m_state.contains("POSAPI")||number("POSVALID")==1)&&
        JointProtocol::integer(m_state,"POS",&counts);
    const bool speedValid=number("SPDV")==1&&JointProtocol::integer(m_state,"SPDm",&speed);
    const long double ratio=m_displayGear->value();
    const long double degrees=static_cast<long double>(counts)*360.0L/16384.0L/ratio;
    const double outputAngle=static_cast<double>(std::fmod(degrees,360.0L));
    const double motorAngle=raw*360.0/16384.0;
    m_gauge->setAngles(motorAngle,motorValid,outputAngle,positionValid);
    m_values["angle"]->setText(motorValid?QStringLiteral("电机绝对角 %1°").arg(motorAngle,0,'f',3):QStringLiteral("电机绝对角 —"));
    m_values["outputPosition"]->setText(positionValid?QStringLiteral("%1°").arg(static_cast<double>(degrees),0,'f',3):QStringLiteral("—"));
    m_values["output"]->setText(speedValid?QStringLiteral("%1 rpm").arg(static_cast<double>(speed/1000.0L/ratio),0,'f',3):QStringLiteral("—"));
}
void MainWindow::receiveParameters(const JointProtocol::Fields &f)
{
    QString communicationResult;
    if(m_checkCommunicationPending) {
        m_checkCommunicationPending=false;
        communicationResult=m_session.fresh()?QStringLiteral("通信正常 · 参数已回读"):QStringLiteral("参数已读取，等待实时数据");
        appendLog(communicationResult);
    }
    const bool firstRead=m_lastParameters.isEmpty();
    m_lastParameters=f;
    qint64 armGrams=0,armMillimeters=0;
    if(!m_preview&&!QSettings().contains("arm/grams")&&JointProtocol::integer(f,"ARMLOADG",&armGrams)&&
        JointProtocol::integer(f,"ARMLOADMM",&armMillimeters)&&!JointProtocol::armLoadCommand(armGrams,armMillimeters).isEmpty()) {
        // Nothing saved on this computer yet: start from the load the device already uses.
        m_armMass->setValue(armGrams/1000.0); m_armDistance->setValue(int(armMillimeters));
        QSettings settings; settings.setValue("arm/grams",armGrams); settings.setValue("arm/millimeters",armMillimeters);
    }
    const auto saved=f.value("NVPARAM");
    QString store=QStringLiteral("设备未提供参数保存功能");
    if(f.value("CFGAPI")=="1") {
        const QStringList states={QStringLiteral("尚无已保存参数"),QStringLiteral("已保存"),QStringLiteral("保存参数与当前型号不匹配"),QStringLiteral("存储不可用")};
        store=states.value(saved.toInt(),QStringLiteral("保存状态未知"));
        if(saved=="1") store+=QStringLiteral(" · 序号 %1 · %2").arg(f.value("NVSEQ"),f.value("CFGDIRTY")=="1"?QStringLiteral("当前值有修改"):QStringLiteral("与当前值一致"));
    }
    m_values["parameterStore"]->setText(store);
    m_values["userEncoder"]->setText(f.value("ENCTYPE",QStringLiteral("MT6816")));
    m_values["encoderDirection"]->setText(f.value("EDIR")=="-1"?QStringLiteral("反向（固定）"):QStringLiteral("正向（固定）"));
    m_values["encoder2"]->setText(f.contains("ENC2")?(f.value("ENC2")=="1"?QStringLiteral("已启用"):QStringLiteral("未启用")):QStringLiteral("未提供"));
    m_values["deviceNode"]->setText(f.value("NODE")); m_values["deviceCanNode"]->setText(f.value("CANID"));
    m_values["deviceBaud"]->setText(f.value("BAUD")+QStringLiteral(" bit/s"));
    m_values["deviceCanBaud"]->setText(f.contains("CANBAUD")?f.value("CANBAUD")+QStringLiteral(" bit/s"):QStringLiteral("未提供"));
    m_values["busProtection"]->setText(f.contains("BUSUV")&&f.contains("BUSOV")?
        QStringLiteral("%1～%2 V · %3").arg(f.value("BUSUV").toDouble()/1000.0,0,'f',1).arg(f.value("BUSOV").toDouble()/1000.0,0,'f',1)
            .arg(f.value("BUSPROT")=="1"?QStringLiteral("已启用"):QStringLiteral("未启用")):QStringLiteral("未提供"));
    m_values["mosProtection"]->setText(f.contains("MOSTMAX")?
        QStringLiteral("%1 °C / %2 ms · %3").arg(f.value("MOSTMAX").toDouble()/1000.0,0,'f',1).arg(f.value("MOSDELAY"))
            .arg(f.value("MOSPROT")=="1"?QStringLiteral("已启用"):QStringLiteral("未启用")):QStringLiteral("未提供"));
    m_values["motorProtection"]->setText(f.value("MOTPROT")=="1"?QStringLiteral("%1 °C · 已启用").arg(f.value("MOTTMAX").toDouble()/1000.0,0,'f',1):QStringLiteral("未启用"));
    m_values["busCurrentProtection"]->setText(f.value("BUSIPROT")=="1"?QStringLiteral("已启用"):QStringLiteral("无母线电流采样"));
    m_values["electricalOffset"]->setText(QStringLiteral("%1 Count").arg(f.value("E0")));
    m_values["uOffset"]->setText(QStringLiteral("%1 ADC Count").arg(f.value("Uoff")));
    m_values["vOffset"]->setText(QStringLiteral("%1 ADC Count").arg(f.value("Voff")));
    m_values["poles"]->setText(f.value("POLES"));
    m_values["encoder"]->setText(QStringLiteral("MT6816 · %1 Count").arg(f.value("ENCRES")));
    m_values["offset"]->setText(QStringLiteral("%1 Count · %2").arg(f.value("E0"),f.value("NVCAL")=="1"?QStringLiteral("已保存"):QStringLiteral("未保存")));
    m_values["profileState"]->setText(f.value("PROFILE")=="1"?
        (f.value("NVCAL")=="1"?QStringLiteral("已固化 · 上电复用本机校准"):QStringLiteral("型号已固化 · 待保存首次校准")):
        QStringLiteral("尚未固化电机配置"));
    if(m_parameterWriteIndex>=0) {
        if(!m_parameterWriteAck) return;
        QString error;
        const auto &step=m_parameterWrites[m_parameterWriteIndex];
        if(!JointParameters::matches(step,f,&error)) { cancelParameterWrite(error+QStringLiteral(" 请重新读取参数。")); return; }
        // Saving an identical snapshot deliberately keeps the sequence and avoids a flash erase.
        if(step.command=="PARAMSAVE" && (f.value("CFGDIRTY")!="0" || f.value("NVPARAM")!="1" ||
            f.value("NVMOTOR")!=m_parameterTarget.value("MTYPE"))) {
            cancelParameterWrite(QStringLiteral("设备未确认参数保存，请重新读取并检查供电。")); return;
        }
        ++m_parameterWriteIndex; m_parameterWriteAck=false;
        QTimer::singleShot(0,this,&MainWindow::continueParameterWrite);
        return;
    }
    // Currents go up to the motor's ceiling (IMAX: 100 series 40 A, 86 series 21 A); 4 A on older firmware.
    qint64 ceiling=0;
    if(!JointProtocol::integer(f,"IMAX",&ceiling)||ceiling<200) ceiling=4000;
    for(const auto key:{"ICC","ICP"}) m_parameters[key]->setMaximum(int(ceiling));
    for(auto i=m_parameters.begin();i!=m_parameters.end();++i) {
        qint64 n=0; if(JointProtocol::integer(f,i.key(),&n)) i.value()->setValue(int(n));
    }
    const int windowIndex=QList<int>{10,20,40}.indexOf(f.value("SWIN").toInt());
    if(windowIndex>=0) m_speedWindow->setCurrentIndex(windowIndex);
    m_performance->setCurrentIndex(f.value("PERF").toInt()); m_limitEnabled->setChecked(f.value("PLIM")=="1");
    // The box shows the model the device runs, or the saved one it is about to be confirmed with.
    // An unconfirmed default leaves the user's choice (blank at first), on the page where it is made.
    if(f.value("MCONF")=="1"||(f.value("PROFILE")=="1"&&f.value("NVMOTOR")==f.value("MTYPE"))) {
        const int model=m_motor->findData(f.value("MTYPE").toInt()); if(model>=0) m_motor->setCurrentIndex(model);
    } else if(firstRead) m_parameterTabs->setCurrentWidget(m_motorPage);
    m_importedMotor=0;
    m_message->setText(!communicationResult.isEmpty()?communicationResult:!m_flashResult.isEmpty()?m_flashResult:
        m_commandResult.isEmpty()?QStringLiteral("参数已从设备读取。"):
        m_commandResult+QStringLiteral("；参数已回读"));
    updateAvailability();
}
JointProtocol::Fields MainWindow::editedParameters() const
{
    JointProtocol::Fields fields;
    for(auto i=m_parameters.cbegin();i!=m_parameters.cend();++i) fields[i.key()]=QString::number(i.value()->value());
    fields["MTYPE"]=QString::number(m_importedMotor?m_importedMotor:m_motor->currentData().toInt());
    fields["SWIN"]=QString::number(QList<int>{10,20,40}[m_speedWindow->currentIndex()]);
    fields["PERF"]=QString::number(m_performance->currentIndex()); fields["PLIM"]=m_limitEnabled->isChecked()?"1":"0";
    return fields;
}
void MainWindow::applyParameters(bool save)
{
    if(!controllable()||!stopped()||number("FLT",1)||number("MCONF")!=1) {
        m_message->setText(QStringLiteral("请先连接设备、确认电机型号并停机。")); return;
    }
    auto fields=editedParameters(); QString error;
    const auto plan=JointParameters::writePlan(fields,&error);
    if(plan.isEmpty()) {m_message->setText(error);return;}
    if(fields.value("MTYPE")!=m_lastParameters.value("MTYPE")) {m_message->setText(QStringLiteral("参数文件型号与设备不同，请选择匹配文件。"));return;}
    if(fields.value("PLIM")=="1" && (number("POS")<fields.value("PMIN").toLongLong() || number("POS")>fields.value("PMAX").toLongLong())) {
        m_message->setText(QStringLiteral("当前位置须在位置限位范围内。")); return;
    }
    if(save && m_lastParameters.value("CFGAPI")!="1") {m_message->setText(QStringLiteral("当前固件不支持断电保存参数。"));return;}
    if(save && fields.value("PLIM")=="1" && (fields.value("PMIN").toLongLong()>0 || fields.value("PMAX").toLongLong()<0)) {
        m_message->setText(QStringLiteral("保存的限位范围须包含零点。"));return;
    }
    m_profileDownload=false;m_parameterTarget=fields; m_parameterWrites=plan; m_parameterSaveRequested=save;
    if(save) {
        JointProtocol::Fields expected={{"MTYPE",fields.value("MTYPE")},{"NVPARAM","1"},{"CFGDIRTY","0"}};
        for(const auto &key:JointParameters::writableKeys()) {
            if(fields.value("PLIM")=="0" && (key=="PMIN"||key=="PMAX")) continue;
            expected[key]=fields.value(key);
        }
        m_parameterWrites.append({"PARAMSAVE",expected});
    }
    m_parameterWriteIndex=0; m_parameterWriteAck=false; m_commandResult.clear();
    updateAvailability(); continueParameterWrite();
}
void MainWindow::downloadProfile()
{
    if(!controllable()||!stopped()||number("FLT",1)||m_lastParameters.value("PROFILEAPI")!="1") {
        m_message->setText(QStringLiteral("请先连接支持电机配置的设备并停机。"));return;
    }
    auto fields=editedParameters();QString error;
    auto plan=JointParameters::writePlan(fields,&error);
    if(plan.isEmpty()){m_message->setText(error);return;}
    if(fields.value("PLIM")=="1" && (fields.value("PMIN").toLongLong()>qMin(qint64(0),number("POS")) ||
        fields.value("PMAX").toLongLong()<qMax(qint64(0),number("POS")))) {
        m_message->setText(QStringLiteral("固化的限位须包含当前位置和零点。"));return;
    }
    const bool selectModel=number("MCONF")!=1||fields.value("MTYPE")!=m_lastParameters.value("MTYPE");
    if(selectModel)plan.prepend({"MOTOR "+fields.value("MTYPE").toLatin1(),{{"MTYPE",fields.value("MTYPE")},{"MCONF","1"}}});
    if(!selectModel&&m_lastParameters.value("CAL")=="1")
        plan.append({"CALSAVE",{{"MTYPE",fields.value("MTYPE")},{"NVCAL","1"},{"NVE0",m_lastParameters.value("E0")}}});
    JointProtocol::Fields expected=fields;
    if(fields.value("PLIM")=="0"){expected.remove("PMIN");expected.remove("PMAX");}
    expected["PROFILE"]="1";expected["NVPARAM"]="1";expected["CFGDIRTY"]="0";expected["NVMOTOR"]=fields.value("MTYPE");
    plan.append({"PROFILESAVE",expected});
    m_profileDownload=true;m_parameterTarget=fields;m_parameterWrites=plan;m_parameterSaveRequested=true;
    m_parameterWriteIndex=0;m_parameterWriteAck=false;m_commandResult.clear();
    updateAvailability();continueParameterWrite();
}
void MainWindow::continueParameterWrite()
{
    if(m_parameterWriteIndex<0) return;
    if(m_parameterWriteIndex==m_parameterWrites.size()) {
        JointParameters::WriteStep finalCheck;
        finalCheck.expected=m_parameterTarget;
        if(m_parameterTarget.value("PLIM")=="0") {
            finalCheck.expected.remove("PMIN"); finalCheck.expected.remove("PMAX");
        }
        QString error;
        if(!JointParameters::matches(finalCheck,m_lastParameters,&error)) {
            cancelParameterWrite(error+QStringLiteral(" 请重新读取参数。")); return;
        }
        const bool save=m_parameterSaveRequested,profile=m_profileDownload;
        const auto actual=m_lastParameters;
        m_parameterWrites.clear(); m_parameterWriteIndex=-1; m_parameterWriteAck=false; m_importedMotor=0;
        m_profileDownload=false;
        m_commandResult=profile?
            (actual.value("NVCAL")=="1"?QStringLiteral("电机配置已固化，上电将复用本机校准"):QStringLiteral("型号和参数已固化；首次校准完成并停机后，请保存本机校准")):
            (save?QStringLiteral("参数已写入并保存，断电保留"):QStringLiteral("参数已写入；尚未保存到设备"));
        receiveParameters(actual); return;
    }
    if(m_session.busy()) {QTimer::singleShot(20,this,&MainWindow::continueParameterWrite);return;}
    const bool selectingModel=m_profileDownload&&m_parameterWrites[m_parameterWriteIndex].command.startsWith("MOTOR ");
    if(!m_session.fresh()||!stopped()||number("CANOWN",1)||number("FLT",1)||(!selectingModel&&number("MCONF")!=1) ||
        (!selectingModel&&m_lastParameters.value("MTYPE")!=m_parameterTarget.value("MTYPE"))) {
        cancelParameterWrite(QStringLiteral("设备状态已改变，参数写入中止。请重新读取。"));return;
    }
    const auto command=m_parameterWrites[m_parameterWriteIndex].command;
    m_message->setText(QStringLiteral("正在写入并核对参数 %1 / %2…").arg(m_parameterWriteIndex+1).arg(m_parameterWrites.size()));
    if(!m_session.requestCommand(command)) cancelParameterWrite(QStringLiteral("无法继续写入参数，请重新读取。"));
}
void MainWindow::cancelParameterWrite(const QString &reason)
{
    if(m_parameterWriteIndex<0) return;
    m_parameterWrites.clear(); m_parameterWriteIndex=-1; m_parameterWriteAck=false; m_parameterSaveRequested=false;m_profileDownload=false;
    m_commandResult=reason;
    if(m_message) m_message->setText(reason);
    updateAvailability();
}
void MainWindow::importParameters()
{
    const auto path=QFileDialog::getOpenFileName(this,QStringLiteral("导入关节参数"),{},QStringLiteral("关节参数 (*.json)"));
    if(path.isEmpty()) return;
    QFile file(path); QString error; JointProtocol::Fields fields;
    if(!file.open(QIODevice::ReadOnly)) {m_message->setText(QStringLiteral("无法打开参数文件。"));return;}
    if(!JointParameters::fromJson(file.read(65537),&fields,&error)) {m_message->setText(error);return;}
    // The currents may go up to the imported motor's ceiling (the connected one may differ).
    for(const auto key:{"ICC","ICP"})
        m_parameters[key]->setMaximum(int(JointProtocol::motorCurrentLimit(fields.value("MTYPE").toInt())));
    for(auto i=m_parameters.begin();i!=m_parameters.end();++i) i.value()->setValue(fields.value(i.key()).toInt());
    m_performance->setCurrentIndex(fields.value("PERF").toInt()); m_limitEnabled->setChecked(fields.value("PLIM")=="1");
    m_speedWindow->setCurrentIndex(QList<int>{10,20,40}.indexOf(fields.value("SWIN").toInt()));
    m_importedMotor=fields.value("MTYPE").toInt();
    m_motor->setCurrentIndex(m_motor->findData(m_importedMotor));
    m_message->setText(QStringLiteral("配置已导入表单。点击“下载并固化电机配置”保存型号及参数。")); updateAvailability();
}
void MainWindow::exportParameters()
{
    const auto json=JointParameters::toJson(editedParameters(),m_values["uid"]->text());
    if(json.isEmpty()) {m_message->setText(QStringLiteral("参数无效，请先检查输入。"));return;}
    const auto path=QFileDialog::getSaveFileName(this,QStringLiteral("导出关节参数"),QStringLiteral("关节参数.json"),QStringLiteral("关节参数 (*.json)"));
    if(path.isEmpty()) return;
    QSaveFile file(path);
    if(!file.open(QIODevice::WriteOnly)||file.write(json)!=json.size()||!file.commit()) {m_message->setText(QStringLiteral("参数文件保存失败。"));return;}
    m_message->setText(QStringLiteral("表单参数已导出；设备中的保存状态请查看下方提示。"));
}
void MainWindow::runConnectionRepair()
{
    // Read-only inventory: recognized USB adapters, their kernel driver and whether this process may open them.
    const auto adapterName=[](const QSerialPortInfo &port)->QString{
        if(SlcanBus::isAdapter(port)) return QStringLiteral("CANable2");
        if(!port.hasVendorIdentifier()) return {};
        switch(port.vendorIdentifier()) {
        case 0x067b: return QStringLiteral("PL2303");
        case 0x1a86: return QStringLiteral("CH340");
        case 0x10c4: return QStringLiteral("CP210x");
        case 0x0403: return QStringLiteral("FTDI");
        default: return {};
        }
    };
    int found=0; QStringList blocked; bool relogin=false;
    for(const auto &port:QSerialPortInfo::availablePorts()) {
        const auto name=adapterName(port);
        if(name.isEmpty()) continue;
        ++found;
        const QFileInfo node(port.systemLocation());
        const auto driver=QFileInfo(QFileInfo(QStringLiteral("/sys/class/tty/%1/device/driver").arg(port.portName())).symLinkTarget()).fileName();
        const bool access=node.isReadable()&&node.isWritable();
        QString state=QStringLiteral("可读写");
        if(!access) {
            blocked.append(port.portName());
            state=QStringLiteral("无读写权限");
#ifdef Q_OS_UNIX
            const gid_t group=node.groupId();
            const auto *entry=getgrgid(group);
            const auto groupName=entry?QString::fromLocal8Bit(entry->gr_name):QString::number(group);
            const auto *user=getpwuid(getuid());
            bool listed=false;
            if(entry&&user) for(char **member=entry->gr_mem;*member;++member) listed=listed||std::strcmp(user->pw_name,*member)==0;
            state+=listed?QStringLiteral("（已在 %1 组，重新登录后生效）").arg(groupName):QStringLiteral("（需加入 %1 组）").arg(groupName);
            relogin=relogin||listed;
#endif
        }
        appendLog(QStringLiteral("驱动检查  %1 · %2 · 驱动 %3 · %4").arg(port.portName(),name,driver.isEmpty()?QStringLiteral("未加载"):driver,state));
    }
    QString summary;
    if(!found) summary=QStringLiteral("驱动检查：未发现 USB 串口或 CAN 适配器");
    else if(blocked.isEmpty()) summary=QStringLiteral("驱动检查：%1 个适配器，均可打开").arg(found);
    else summary=QStringLiteral("驱动检查：%1 无读写权限%2").arg(blocked.join(QStringLiteral("、")),
        relogin?QStringLiteral("，重新登录后生效"):QStringLiteral("，需加入 dialout 组"));
    appendLog(summary);
    m_message->setText(summary);
}
void MainWindow::flashFirmware()
{
    if(!m_flash->isEnabled()||m_flasher->running()) return;
    if(!m_flasher->available()){m_message->setText(QStringLiteral("此版本没有附带固件"));return;}
    // Halting the controller drops a held arm, and a position not yet saved is lost.
    const auto refusal=[this]()->QString{
        if(!m_session.isOpen()) return {};
        if(!m_session.fresh()||!stopped()) return QStringLiteral("请先停机再烧写固件");
        if(number("NVPOS",1)==2) return QStringLiteral("位置尚未保存，请稍候再烧写");
        static const QRegularExpression uid(QStringLiteral("^[0-9A-Fa-f]{24}$"));
        if(!uid.match(m_info.value("UID")).hasMatch()) return QStringLiteral("读不到设备编号，请重新连接后再烧写");
        if(m_session.busy()) return QStringLiteral("请稍候再烧写");
        return {};
    };
    if(const auto why=refusal();!why.isEmpty()){m_message->setText(why);return;}
    const bool open=m_session.isOpen();
    const auto question=open?QStringLiteral("烧写配套固件？\n控制器会重启。"):
        QStringLiteral("未连接设备，无法确认电机已停止。\n仍要烧写配套固件？");
    const bool yes=m_confirm?m_confirm(question):
        QMessageBox::question(this,QStringLiteral("烧写固件"),question)==QMessageBox::Yes;
    if(!yes) return;
    // The device may have changed while the question was open.
    if(!m_flash->isEnabled()||m_flasher->running()||m_connecting||m_session.isOpen()!=open)
        {m_message->setText(QStringLiteral("连接状态已改变，请重试"));return;}
    if(const auto why=refusal();!why.isEmpty()){m_message->setText(why);return;}
    m_reconnectAfterFlash=open;
    m_reconfirmUid=m_info.value("UID");
    m_reconfirmModel=open&&number("MCONF")==1&&!m_reconfirmUid.isEmpty()?int(number("MTYPE")):0;
    ++m_flashRun;
    m_flasher->setExpectedUid(open?m_info.value("UID"):QString());
    m_session.disconnectPort(); // also cancels an automatic reconnect that is still waiting
    m_message->setText(QStringLiteral("正在烧写固件…"));
    m_flasher->start();
    updateAvailability();
}
void MainWindow::flashFinished(bool ok,const QString &message)
{
    m_flash->setText(QStringLiteral("烧写固件"));
    m_message->setText(message);
    if(!ok) m_reconfirmModel=0;
    else m_reconfirmUntil=m_receiveClock.elapsed()+30000;
    if(m_reconnectAfterFlash) {
        m_reconnectAfterFlash=false; m_flashResult=message;
        // The controller boots in about a second.
        QTimer::singleShot(1500,this,[this,message,run=m_flashRun]{
            if(run!=m_flashRun||m_session.isOpen()||m_connecting||m_flasher->running()) return;
            m_connect->click();
            m_message->setText(message);
        });
    }
    updateAvailability();
}
void MainWindow::exportCommunicationLog()
{
    const auto path=QFileDialog::getSaveFileName(this,QStringLiteral("导出通信记录"),
        QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath(
            QStringLiteral("关节通信记录-%1.txt").arg(QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss"))),QStringLiteral("文本文件 (*.txt)"));
    if(path.isEmpty())return;
    QSaveFile file(path);
    const auto data=(QStringLiteral("华研科技 关节控制台 %1\n%2\n设备编号：%3\n\n")
        .arg(QCoreApplication::applicationVersion(),findChild<QLabel*>("linkDetails")->text(),m_values["uid"]->text())+m_log->toPlainText()+'\n').toUtf8();
    if(!file.open(QIODevice::WriteOnly)||file.write(data)!=data.size()||!file.commit())
        m_message->setText(QStringLiteral("记录保存失败，请检查目录权限。"));
    else m_message->setText(QStringLiteral("通信记录已导出。"));
}
void MainWindow::send(const QByteArray &command)
{
    m_commandResult.clear();
    if(!m_session.requestCommand(command)) m_message->setText(QStringLiteral("当前不能发送：等待有效遥测或上一条命令完成。"));
}
void MainWindow::sendMotion()
{
    if(m_controlTabs->currentIndex()==1) {
        const int rpm=m_speed->value()*(m_speedDirection->currentIndex()==1?-1:1);
        if(rpm && std::abs(rpm)<10) { m_message->setText(QStringLiteral("转速须为0或至少10 rpm。")); return; }
        send((m_speedSource->currentIndex()==1?QByteArray("IFSPEED "):QByteArray("SPEED "))+QByteArray::number(rpm));
    } else if(m_controlTabs->currentIndex()==2) send((m_positionType->currentIndex()==1?QByteArray("MOVE "):QByteArray("POSITION "))+QByteArray::number(m_position->value()));
}
bool MainWindow::savedModelPending() const
{
    // PROFILE=1: the device kept its model through the reset and only waits for MOTOR n (PROTOCOL.md).
    const auto type=m_state.value("MTYPE");
    return number("MCONF")!=1&&m_lastParameters.value("PROFILE")=="1"&&m_lastParameters.value("NVMOTOR")==type&&
        m_motor->findData(type.toInt())>=0;
}
bool MainWindow::armSupported() const
{ return JointProtocol::hasCapability(m_info,QStringLiteral("ARM")); }
QByteArray MainWindow::armLoad() const
{ return JointProtocol::armLoadCommand(qRound64(m_armMass->value()*1000),m_armDistance->value()); }
// deg/s^2, easy on the gear and the motor shaft (ARM.md 3.2). Newer firmware caps it itself; older
// firmware starts and stops with all the current it may use unless it is told this.
static constexpr qint64 ArmSoftAcceleration=200;
QByteArray MainWindow::armConfig() const
{
    const auto soft=[this](const char *key){
        qint64 n=0; return JointProtocol::integer(m_lastParameters,QString::fromLatin1(key),&n)?qMin(n,ArmSoftAcceleration):ArmSoftAcceleration;
    };
    // No separate descent limit (ARM.md 3.1a): the arm goes down as fast as up (down = vmax), inside what
    // the motor and the dump load can take. The current is what ICC/ICP allow (ARMIMAX; 10 A without it).
    // The dump power only to firmware that has it (PARAMS ARMDUMP): older firmware refuses a sixth value.
    qint64 known=0;
    const qint64 speed=m_armSpeed->value(),dump=JointProtocol::integer(m_lastParameters,"ARMDUMP",&known)?m_armDump->value():-1;
    const auto command=JointProtocol::armConfigCommand(speed,soft("ARMACC"),soft("ARMDEC"),armCurrent(),speed,dump);
    return command.isEmpty()?JointProtocol::armConfigCommand(speed,ArmSoftAcceleration,ArmSoftAcceleration,10000,speed,dump):command;
}
qint64 MainWindow::armCurrent() const
{ qint64 n=0; return JointProtocol::integer(m_lastParameters,"ARMIMAX",&n)?n:10000; }
bool MainWindow::armLoadPending() const
{
    qint64 grams=0,millimeters=0;
    if(JointProtocol::integer(m_lastParameters,"ARMLOADG",&grams)&&JointProtocol::integer(m_lastParameters,"ARMLOADMM",&millimeters))
        return JointProtocol::armLoadCommand(grams,millimeters)!=armLoad();
    return armLoad()!=m_armLoadSent;
}
bool MainWindow::armConfigPending() const
{
    qint64 speed=0,down=0,dump=0,current=0,acceleration=0,deceleration=0;
    if(JointProtocol::integer(m_lastParameters,"ARMVMAX",&speed))
        // An older separate descent limit (ARMVDN below the top speed) is cleared with the next move.
        return speed!=m_armSpeed->value()||(JointProtocol::integer(m_lastParameters,"ARMVDN",&down)&&down!=speed)||
            (JointProtocol::integer(m_lastParameters,"ARMDUMP",&dump)&&dump!=m_armDump->value())||
            (JointProtocol::integer(m_lastParameters,"ARMACC",&acceleration)&&acceleration>ArmSoftAcceleration)||
            (JointProtocol::integer(m_lastParameters,"ARMDEC",&deceleration)&&deceleration>ArmSoftAcceleration)||
            (JointProtocol::integer(m_lastParameters,"ARMCUR",&current)&&current!=armCurrent());
    return armConfig()!=m_armConfigSent;
}
void MainWindow::calibrateArm()
{
    if(!m_armCalibrate->isEnabled()) return;
    // The model is confirmed here too after a reset: name it, the motor on the joint may have been swapped.
    auto question=QStringLiteral("摆臂垂直向下了吗？\n校准时会转一整圈，周围不能有障碍。");
    const bool confirmModel=number("MCONF")!=1;
    const auto type=m_state.value("MTYPE");
    if(confirmModel) {
        if(!savedModelPending()) return;
        question+=QStringLiteral("\n\n电机：%1").arg(m_motor->itemText(m_motor->findData(type.toInt())));
    }
    const bool confirmed=m_confirm?m_confirm(question):
        QMessageBox::question(this,QStringLiteral("一键校准"),question)==QMessageBox::Yes;
    // The device may have changed while the question was open.
    updateAvailability();
    if(!confirmed||!m_armCalibrate->isEnabled()) return;
    // A failed calibration keeps the controller running: ARMLOAD would be refused, and the load
    // inputs were locked since the last ARMCAL wrote it.
    QList<QByteArray> steps;
    if(number("MCONF")!=1) {
        // Only the model the user just saw: a reset or swap while the question was open starts over.
        if(!confirmModel||m_state.value("MTYPE")!=type||!savedModelPending()) return;
        steps.append("MOTOR "+type.toLatin1());
    }
    // A fresh zero every time: the user just confirmed the arm hangs straight down, and a stored position
    // is stale after a repair or a remount (2026-12-14: 174 deg off, the calibration stalled). Not while
    // the arm controller runs; with soft limits on (refused) only when the position is lost.
    if(!JointProtocol::armActive(m_state)&&((stopped()&&!number("PLIM",1))||number("MCONF")!=1||number("POSVALID",1)!=1))
        steps.append("ZEROPOS");
    if(!JointProtocol::armActive(m_state)) steps.append(armLoad());
    // The current the load needs (the motor's maximum) before the calibration checks it, as before a move.
    if(armConfigPending()) steps.append(armConfig());
    steps.append("ARMCAL");
    startArmSequence(steps);
}
void MainWindow::moveArm()
{
    m_armTarget->interpretText();
    if(!m_armMove->isEnabled()) return;
    startArmMotion(JointProtocol::armMoveCommand(qRound64(m_armTarget->value()*1000)));
}
void MainWindow::swingArm()
{
    m_armSwingA->interpretText(); m_armSwingB->interpretText();
    if(!m_armSwing->isEnabled()) return;
    startArmMotion(JointProtocol::armSwingCommand(qRound64(m_armSwingA->value()*1000),qRound64(m_armSwingB->value()*1000)));
}
void MainWindow::measureBacklash()
{
    if(!m_backlashStart->isEnabled()) return;
    startArmMotion("ARMBL");
}
void MainWindow::startArmMotion(const QByteArray &command)
{
    if(command.isEmpty()) return;
    QList<QByteArray> steps;
    // ARMLOAD only with the arm controller off (a running arm keeps the device's load); ARMCFG also while holding.
    if(!JointProtocol::armActive(m_state)&&armLoadPending()) steps.append(armLoad());
    if(armConfigPending()) steps.append(armConfig());
    steps.append(command);
    startArmSequence(steps);
}
void MainWindow::startArmSequence(const QList<QByteArray> &steps)
{
    m_armSteps=steps; m_armStep.clear();
    continueArmSequence();
}
void MainWindow::continueArmSequence()
{
    if(m_armSteps.isEmpty()||!m_armStep.isEmpty()) return;
    if(!m_session.isOpen()) { cancelArmSequence(); return; }
    // Each step waits for the readback of the previous one.
    if(m_session.busy()) { m_armTimer->start(20); updateAvailability(); return; }
    // A motion command from standstill waits for READY=1 (at most 2 s): saving ARMLOAD/ARMCFG to flash
    // and MOTOR n drop it for a moment, and the device refuses motion while not ready.
    const auto &next=m_armSteps.first();
    const bool motion=next=="ARMCAL"||next=="ARMHOLD"||next=="ARMBL"||next.startsWith("ARM ")||next.startsWith("ARMSWING ");
    if(!motion) m_armReadyWait.invalidate();
    else if(!m_armReadyWait.isValid()) m_armReadyWait.start();
    if(motion&&stopped()&&number("READY")!=1&&m_armReadyWait.elapsed()<2000) {
        m_armTimer->start(50); updateAvailability(); return;
    }
    m_armStep=m_armSteps.takeFirst();
    if(m_armStep=="ZEROPOS"&&number("POSVALID",1)==1&&number("PLIM",1)) { m_armStep.clear(); m_armTimer->start(0); updateAvailability(); return; }
    m_commandResult.clear();
    if(!m_session.requestCommand(m_armStep)) {
        cancelArmSequence();
        m_message->setText(QStringLiteral("当前不能发送：等待有效遥测或上一条命令完成。"));
    }
    updateAvailability();
}
void MainWindow::cancelArmSequence()
{
    m_armSteps.clear(); m_armStep.clear(); m_armReadyWait.invalidate();
    if(m_armTimer) m_armTimer->stop();
}
void MainWindow::updateArmDisplay()
{
    JointProtocol::ArmTelemetry arm;
    const bool known=armSupported()&&JointProtocol::armTelemetry(m_state,&arm);
    const auto none=QStringLiteral("—");
    const bool calibrating=known&&arm.state==JointProtocol::Arm::Calibrating;
    m_armProgress->setVisible(calibrating); m_values["armCalibration"]->setVisible(!calibrating);
    m_armProgress->setValue(calibrating?arm.progress:0);
    QString calibration=none;
    if(known) {
        const auto reason=JointProtocol::armFailureText(arm.failure);
        const auto failed=reason.isEmpty()?QStringLiteral("校准失败"):QStringLiteral("校准失败：%1").arg(reason);
        if(arm.state==JointProtocol::Arm::CalibrationFailed) calibration=failed;
        else if(arm.calibrated) calibration=QStringLiteral("已校准");
        else calibration=arm.failure?failed:QStringLiteral("未校准");
    }
    m_values["armCalibration"]->setText(calibration);
    const QStringList states={QStringLiteral("关闭"),QStringLiteral("校准中"),QStringLiteral("移动中"),QStringLiteral("刹车保持"),QStringLiteral("关闭"),
        QStringLiteral("齿隙测量")};
    m_values["armState"]->setText(!known?none:arm.bridge==JointProtocol::Arm::Braking?QStringLiteral("刹车下放"):
        arm.swinging?QStringLiteral("摆动"):states.value(arm.state,none));
    const auto degrees=[](qint64 millidegrees){return QStringLiteral("%1°").arg(millidegrees/1000.0,0,'f',3);};
    m_values["armAngle"]->setText(known&&arm.calibrated?degrees(arm.angle):none);
    // Zero error and zero settling time: no move has been recorded yet.
    const bool settled=known&&(arm.settleMs>0||arm.error!=0);
    m_values["armError"]->setText(settled?degrees(arm.error):none);
    m_values["armSettle"]->setText(settled?QStringLiteral("%1 ms").arg(arm.settleMs):none);
    m_values["armMoves"]->setText(known?QStringLiteral("%1 次").arg(arm.moves):none);
    // Gear backlash (ARMBL): the last result, or the progress while measuring.
    const bool measuring=known&&arm.state==JointProtocol::Arm::Backlash;
    m_backlashProgress->setVisible(measuring); m_values["backlashStatus"]->setVisible(!measuring);
    m_backlashProgress->setValue(measuring?arm.progress:0);
    const bool result=known&&!measuring&&arm.backlash>=0;
    m_values["backlashResult"]->setText(result?degrees(arm.backlash):none);
    m_values["backlashSpread"]->setText(result&&arm.backlashSpread>=0?degrees(arm.backlashSpread):none);
    QString status=none;
    if(known&&!arm.calibrated) status=QStringLiteral("未校准");
    else if(known&&arm.backlashFailure==3) status=JointProtocol::armBacklashFailureText(3);
    else if(known&&arm.backlashFailure) status=QStringLiteral("失败：%1").arg(JointProtocol::armBacklashFailureText(arm.backlashFailure));
    else if(result) status=QStringLiteral("已完成 · %1 次").arg(arm.backlashStrokes);
    m_values["backlashStatus"]->setText(status);
}
void MainWindow::fitArmPage()
{
    for(auto *widget:{m_armPage,m_backlashPage}) {
        auto *scroll=static_cast<QScrollArea*>(widget);
        QWidget *page=scroll->widget();
        if(!page) continue;
        // Only while it is the open tab: the tab stack is as tall as its tallest page.
        const int width=scroll->viewport()->width();
        const int height=m_controlTabs->currentWidget()!=widget?0:
            (page->hasHeightForWidth()?page->heightForWidth(width):page->sizeHint().height())+scroll->height()-scroll->viewport()->height();
        if(scroll->minimumHeight()!=height) scroll->setMinimumHeight(height);
    }
}
bool MainWindow::eventFilter(QObject *watched,QEvent *event)
{
    if(event->type()==QEvent::Wheel&&(qobject_cast<QAbstractSpinBox*>(watched)||qobject_cast<QComboBox*>(watched))) {
        event->ignore(); // propagate to the enclosing scroll area
        return true;
    }
    if(m_armPage&&event->type()==QEvent::Resize&&(watched==static_cast<QScrollArea*>(m_armPage)->viewport()||
        watched==static_cast<QScrollArea*>(m_backlashPage)->viewport())) fitArmPage();
    if(watched==m_armTarget&&event->type()==QEvent::KeyPress) {
        const auto key=static_cast<QKeyEvent*>(event)->key();
        if((key==Qt::Key_Return||key==Qt::Key_Enter)&&m_armMove->isEnabled()) { moveArm(); return true; }
    }
    return QMainWindow::eventFilter(watched,event);
}
void MainWindow::appendLog(const QString &line)
{
    const auto entry=QTime::currentTime().toString("HH:mm:ss.zzz")+QStringLiteral("  ")+line;
    m_log->appendPlainText(entry);
    const auto directory=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+"/logs";
    if(!QDir().mkpath(directory))return;
    const auto path=directory+"/"+QDate::currentDate().toString("yyyy-MM-dd")+".log";
    QFile file(path);
    // Retain one bounded daily log and one previous chunk; never write into the package.
    if(file.size()>5*1024*1024){QFile::remove(path+".previous");file.rename(path+".previous");file.setFileName(path);}
    if(file.open(QIODevice::WriteOnly|QIODevice::Append))file.write(entry.toUtf8()+'\n');
}
void MainWindow::closeEvent(QCloseEvent *event)
{
    // Stopping OpenOCD halfway leaves the controller without a working program.
    if(m_flasher->running()){m_message->setText(QStringLiteral("烧写中，请等待完成"));event->ignore();return;}
    saveConnectionSettings();m_session.disconnectPort(); event->accept();
}
void MainWindow::showPreviewData()
{
    m_preview=true;
    receiveInfo(JointProtocol::parseFields("INFO API=1 FWVER=65541 RS485API=1 CANAPI=1 UID=DEMO-NOT-A-DEVICE HW=STM32G473"));
    receiveParameters(JointProtocol::parseFields("PARAMS API=1 ICC=800 ICP=800 IPT=0 IRT=2000 IRATE=5000 IFRATE=5000 SKP=2500 SKI=5000 PPK=20 SWIN=40 MTYPE=3 POLES=13 ENCRES=16384 E0=2048 NVCAL=0 PVEL=200"));
    for(int i=0;i<201;++i) {
        const double t=i/10.0;
        auto f=JointProtocol::parseFields("TELEM API=1 MS=0 ST=RUN MODE=SPEED EN=1 MOE=1 START=0 FLT=0 ANG=4096 ENC=1 SPDm=0 SPDV=1 POS=0 PTGT=0 IQ=0 BUSmV=24030 MOSmC=32600 MOSOK=1 MTYPE=3 MCONF=1 GEAR=6 RMAX=2500 CANOWN=0 PLIM=0 READY=1");
        f["MS"]=QString::number(i*100); f["SPDm"]=QString::number(qRound(120000*(1-std::exp(-t/2))+2000*std::sin(t*2)));
        f["POS"]=QString::number(qRound(t*800)); f["IQ"]=QString::number(qRound(180+30*std::sin(t*1.6)));
        receiveTelemetry(f);
    }
    m_linkStatus->setText(QStringLiteral("演示数据 · 未连接硬件"));
    m_motorState->setText(QStringLiteral("演示预览 · 控制已禁用"));
    m_message->setText(QStringLiteral("演示模式 · 数据仅供预览"));
    updateAvailability();
}
