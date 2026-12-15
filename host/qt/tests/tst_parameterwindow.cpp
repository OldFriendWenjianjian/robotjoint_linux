#include "mainwindow.h"
#include "fakecanable.h"
#include "firmwareflasher.h"
#include "telemetrywidgets.h"
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QTemporaryDir>
#include <QLabel>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QScrollArea>
#include <QScrollBar>
#include <QSpinBox>
#include <QTabWidget>
#include <QTimer>
#include <QtTest>
#include <QAbstractScrollArea>
#include <QApplication>
#include <QWheelEvent>
#include <QtTest/qtestwheel.h>
#include <algorithm>
#include <cstring>

namespace {
JointProtocol::Fields defaults()
{
    return JointProtocol::parseFields("PARAMS API=1 TAPI=1 CAPI=1 NVAPI=1 SKP=2500 SKI=5000 PPK=40 SWIN=20 ICC=800 ICP=800 IPT=0 IRT=2000 IRATE=5000 IFRATE=5000 IUSED=0 NVCAL=0 NVE0=0 MTYPE=3 MCONF=1 GEAR=6 POLES=13 EDIR=-1 E0=0 Uoff=2075 Voff=2064 PERF=0 RMAX=2500 PVEL=200 VLIM=1000 SMOD=80 PLIM=0 PMIN=-1000000000 PMAX=1000000000 CANID=1 NODE=1 BAUD=115200 CAL=0 ENCRES=16384 CFGAPI=1 NVPARAM=1 NVSEQ=7 NVMOTOR=3 CFGDIRTY=0 PROFILEAPI=1 PROFILE=0");
}
QByteArray line(const JointProtocol::Fields &fields)
{
    QByteArray result="PARAMS";
    for(auto i=fields.cbegin();i!=fields.cend();++i) result+=' '+i.key().toLatin1()+'='+i.value().toLatin1();
    return result;
}
class Device final:public QIODevice {
public:
    Device(){open(ReadWrite|Unbuffered);}
    JointProtocol::Fields parameters=defaults();
    QList<QByteArray> commands;
    QList<QByteArray> allCommands;
    ~Device() override { if(qEnvironmentVariableIsSet("DUMPCMDS")) fprintf(stderr,"CMDS %s\n",commands.join('|').constData()); }
    bool refuseTune=false,mismatchTune=false,lateMismatch=false,oldFirmware=false;
    QByteArray positionState;
    qint64 position=0,speed=0,angle=123;
    int busMv=24000,ready=1;
    bool confirmed=true;        // MCONF; MOTOR n sets it
    bool refuseMotor=false;
    bool encoderFree=false;     // CAPS IFSPEED
    bool encoderFreeRunning=false; // TELEM MODE=IFSPEED after IFSPEED n
    QByteArray uid="00320024463050172038394D";
    bool saveBlip=false;        // ARMLOAD/ARMCFG drop READY for the next telemetry replies (flash write)
    bool lateSave=false;        // ... only after one more READY=1 reply (the save starts late)
    int blip=0, blipDelay=0;
    bool lateArmed=false;       // lateSave: the save starts with the next motion command (not a race with the polls)
    QByteArray positionAfterMotor; // positionState once MOTOR n restored (or failed to restore) the position
    qint64 ms=1000;
    // Swing arm (firmware/ARM.md): CAPS ARM plus the TELEM and PARAMS fields.
    bool arm=false,armOk=false;
    int armState=0,armProgress=0,armFailure=0;
    int armBridge=0; // ARMBR: 2 the arm controller runs, 1 damping brake after STOP
    bool armSwing=false; // ARMSW: ARMSWING goes back and forth
    qint64 armTarget=0;
    QByteArray armRefusal; // reply to ARM instead of accepting it
    bool backlash=false;   // ARMBL fields in TELEM (gear backlash measurement)
    qint64 armBacklash=-1,armBacklashSpread=-1;int armBacklashStrokes=0,armBacklashFailure=0;
    void enableArm() {
        arm=true;
        for(const auto &field:QByteArray("ARMLOADG=0 ARMLOADMM=0 ARMVMAX=180 ARMACC=1200 ARMDEC=2400 ARMCUR=5000").split(' '))
            parameters.insert(QString::fromLatin1(field.split('=').first()),QString::fromLatin1(field.split('=').last()));
    }
    bool isSequential() const override{return true;}
    qint64 bytesAvailable() const override{return incoming.size()+QIODevice::bytesAvailable();}
protected:
    qint64 readData(char *data,qint64 size) override {
        const auto n=qMin(size,qint64(incoming.size()));std::memcpy(data,incoming.constData(),size_t(n));incoming.remove(0,n);return n;
    }
    qint64 writeData(const char *data,qint64 size) override {
        const QByteArray command=QByteArray(data,size).trimmed();
        QTimer::singleShot(1,this,[this,command]{respond(command);});
        return size;
    }
private:
    QByteArray incoming;
    void respond(const QByteArray &command) {
        allCommands.append(command);
        QByteArray reply;
        if(command=="INFO") reply=QByteArray("INFO API=1 FWVER=65542 RS485API=1 CANAPI=1 NODE=1 CANID=1 UID=00320024463050172038394D ENCRES=16384 HW=STM32G473 CAPS=TELEM,PARAMS,SPEED,POSITION,CURRENTCFG,TUNE,CALSTORE,PARAMSTORE")+(arm?",ARM":"")+(encoderFree?",IFSPEED":"");
        if(command=="INFO") reply.replace("UID=00320024463050172038394D","UID="+uid);
        else if(command=="TELEM") {
            reply="TELEM API=1 MS="+QByteArray::number(ms+=100)+" ST=WAIT MODE=OFF EN=0 MOE=0 START=0 FLT=0 ANG="+QByteArray::number(angle)+" ENC=1 SPDm="+QByteArray::number(speed)+" SPDV=1 POS="+QByteArray::number(position)+" PTGT=0 IQ=0 BUSmV=24000 MOSmC=30000 MOSOK=1 MTYPE=3 MCONF=1 GEAR=6 RMAX=2500 CANOWN=0 PLIM=0 READY=1";
            reply.replace("PLIM=0","PLIM="+parameters.value("PLIM","0").toLatin1());
            reply.replace("MTYPE=3","MTYPE="+parameters.value("MTYPE","3").toLatin1());
            reply.replace("GEAR=6","GEAR="+parameters.value("GEAR","6").toLatin1());
            reply+=positionState;
            if(encoderFreeRunning) reply.replace("ST=WAIT MODE=OFF EN=0 MOE=0","ST=RUN MODE=IFSPEED EN=1 MOE=1");
            if(arm) {
                if(armBridge==2) reply.replace("ST=WAIT MODE=OFF EN=0 MOE=0","ST=RUN MODE=ARM EN=1 MOE=1");
                if(armBridge==1) reply.replace("ST=WAIT MODE=OFF EN=0 MOE=0","ST=WAIT MODE=ARM EN=0 MOE=1");
                reply+=" ARMBR="+QByteArray::number(armBridge)+" ARMST="+QByteArray::number(armState)+" ARMCALP="+QByteArray::number(armProgress)+" ARMOK="+(armOk?"1":"0")+
                    " ARMANG="+QByteArray(armOk?"12345":"0")+" ARMTGT="+QByteArray::number(armTarget)+" ARMVEL=0 ARMERR="+
                    QByteArray(armOk?"-8":"0")+" ARMSETMS="+QByteArray(armOk?"85":"0")+" ARMN=3 ARMFAIL="+QByteArray::number(armFailure)+
                    " ARMSW="+(armSwing?"1":"0");
                if(backlash) reply+=" ARMBL="+QByteArray::number(armBacklash)+" ARMBLSP="+QByteArray::number(armBacklashSpread)+
                    " ARMBLN="+QByteArray::number(armBacklashStrokes)+" ARMBLF="+QByteArray::number(armBacklashFailure);
            }
            reply.replace("BUSmV=24000","BUSmV="+QByteArray::number(busMv));
            reply.replace("READY=1","READY="+QByteArray::number(ready));
            if(!confirmed) reply.replace("MCONF=1","MCONF=0").replace("READY=1","READY=0");
            if(blip>0) {reply.replace("READY=1","READY=0");--blip;}
            else if(blipDelay>0&&--blipDelay==0) lateArmed=true;
        } else if(command=="PARAMS") {
            auto fields=parameters;
            fields["MCONF"]=confirmed?"1":"0";
            if(oldFirmware) for(const auto key:{"CFGAPI","NVPARAM","NVSEQ","NVMOTOR","CFGDIRTY","PROFILEAPI","PROFILE"}) fields.remove(key);
            reply=line(fields);
        } else {
            commands.append(command);
            const auto words=command.split(' ');const auto verb=words.first();
            if(verb=="TUNE"&&refuseTune) reply="ERR TUNE REFUSED";
            else if(arm&&verb=="ARMLOAD"&&armBridge==2) reply="ERR ARMLOAD REQUIRES ARM STOPPED";
            else if(arm&&verb=="ARMCFG"&&armBridge==2&&armState==1) reply="ERR ARMCFG RANGE OR CALIBRATING";
            else if(arm&&(verb=="ARMCAL"||verb=="ARM"||verb=="ARMSWING")&&armBridge==0&&(blip>0||!ready||lateArmed)) {
                reply="ERR NOT READY; CHECK TELEM READY/ENC/FLT";
                if(lateArmed) {lateArmed=false;blip=3;}
            }
            else if(arm&&verb=="ARMLOAD") {
                if(saveBlip) {if(lateSave) blipDelay=1; else blip=3;}
                parameters["ARMLOADG"]=QString::fromLatin1(words.value(1));parameters["ARMLOADMM"]=QString::fromLatin1(words.value(2));
                reply="OK ARMLOAD G="+words.value(1)+" MM="+words.value(2);
            } else if(arm&&verb=="ARMCFG") {
                if(saveBlip) blip=3;
                const QStringList keys={"ARMVMAX","ARMACC","ARMDEC","ARMCUR"};
                for(qsizetype i=0;i<keys.size();++i) parameters[keys[i]]=QString::fromLatin1(words.value(i+1));
                if(parameters.contains("ARMVDN")) parameters["ARMVDN"]=QString::fromLatin1(words.value(words.size()>5?5:1));
                if(parameters.contains("ARMDUMP")) parameters["ARMDUMP"]=QString::fromLatin1(words.value(6,"0"));
                reply="OK ARMCFG";
            } else if(arm&&verb=="ARMCAL") {armState=1;armBridge=2;armProgress=0;armSwing=false;reply="OK ARMCAL STARTED";}
            else if(arm&&verb=="ARM") {
                if(!armRefusal.isEmpty()) reply=armRefusal;
                else {armState=2;armBridge=2;armSwing=false;armTarget=words.value(1).toLongLong();reply="OK ARM TARGET="+words.value(1);}
            } else if(arm&&verb=="ARMSWING") {
                if(!armRefusal.isEmpty()) reply=armRefusal;
                else {armState=2;armBridge=2;armSwing=true;armTarget=words.value(1).toLongLong();reply="OK ARMSWING A="+words.value(1)+" B="+words.value(2);}
            } else if(arm&&verb=="ARMBL") {
                if(!armRefusal.isEmpty()) reply=armRefusal;
                else {armState=5;armBridge=2;armSwing=false;armProgress=0;armBacklash=armBacklashSpread=-1;armBacklashFailure=0;reply="OK ARMBL STARTED";}
            } else if(arm&&verb=="ARMHOLD") {
                if(armState==5) armBacklashFailure=3;
                armState=3;armBridge=2;armSwing=false;reply="OK ARMHOLD ANG=12345";
            }
            else if(verb=="MOTOR"&&refuseMotor) reply="ERR MOTOR REQUIRES STOP";
            else if(verb=="MOTOR") {
                confirmed=true;
                parameters["MTYPE"]=QString::fromLatin1(words.value(1));
                if(!positionAfterMotor.isEmpty()) positionState=positionAfterMotor;
                if(positionState.contains("POSVALID=0")) ready=0;
                reply="OK MOTOR TYPE="+words.value(1);
            } else if(verb=="ZEROPOS") {
                positionState.replace("POSVALID=0","POSVALID=1").replace("NVPOS=4","NVPOS=2");ready=1;armOk=false;
                reply="OK ZEROPOS";
            }
            else if(encoderFree&&verb=="IFSPEED") {
                if(words.value(1)!="0") encoderFreeRunning=true;
                reply="OK IFSPEED RPM="+words.value(1);
            }
            else if(verb=="STOP") {
                encoderFreeRunning=false;
                // A running arm is lowered under a damping brake before PWM turns off.
                reply=armBridge?"OK STOP ARM BRAKE":"OK STOP PWM OFF";
                if(armBridge) armBridge=1;
                if(armState==5) armBacklashFailure=3;
                if(armState!=4) armState=0;
                armSwing=false;
            }
            else {
                QStringList keys;
                if(verb=="PERF") {keys={"PERF"};parameters["VLIM"]="1000";}
                else if(verb=="TUNE") keys={"SKP","SKI","PPK","SWIN"};
                else if(verb=="CURRENT") keys={"ICC","ICP","IPT","IRT","IRATE","IFRATE"};
                else if(verb=="PVEL") keys={"PVEL"};
                else if(verb=="VLIM") keys={"VLIM"};
                else if(verb=="STARTMOD") keys={"SMOD"};
                else if(command=="LIMIT OFF") {parameters["PLIM"]="0";parameters["PMIN"]="-1000000000";parameters["PMAX"]="1000000000";if(lateMismatch) parameters["SKP"]="2900";}
                else if(verb=="LIMIT") {keys={"PMIN","PMAX"};parameters["PLIM"]="1";}
                else if(verb=="PARAMSAVE") {
                    parameters["NVPARAM"]="1";parameters["CFGDIRTY"]="0"; // same sequence is valid for a duplicate snapshot
                }
                else if(verb=="PROFILESAVE") {
                    parameters["PROFILE"]="1";parameters["NVPARAM"]="1";parameters["CFGDIRTY"]="0";
                }
                else if(verb=="CALSAVE") {parameters["NVCAL"]="1";parameters["NVE0"]=parameters["E0"];}
                for(qsizetype i=0;i<keys.size();++i) parameters[keys[i]]=QString::fromLatin1(words.value(i+1));
                if(verb=="TUNE"&&mismatchTune) parameters["SKP"]="2900";
                reply="OK "+verb;
            }
        }
        incoming+=reply+'\n';emit readyRead();
    }
};
void attach(MainWindow &window,Device &device)
{
    auto *serial=window.findChild<SerialSession*>();
    Q_ASSERT(serial);serial->attachDevice(&device,SerialSession::Transport::TextUart,1);
}
}
class ParameterWindowTest:public QObject {
    Q_OBJECT
private slots:
    void initTestCase() {
        QCoreApplication::setOrganizationName("HuayanTests");QCoreApplication::setApplicationName("ParameterWindow");
    }
    void init() {
        QSettings().clear();QSettings().setValue("connection/type",int(DeviceSession::Transport::TextUart));
    }
    void wheelScrollsPageWithoutEditingFields() {
        MainWindow window;window.resize(780,600);window.show();
        QVERIFY(QTest::qWaitForWindowExposed(&window));
        auto *address=window.findChild<QSpinBox*>("address");
        auto *transport=window.findChild<QComboBox*>("transport");
        QVERIFY(address&&transport);
        transport->setCurrentIndex(1); // RS485: the node address field is editable
        // A real wheel turn: delivered by the window system to whatever is under the pointer.
        const auto turn=[&window](QWidget *field,int steps) {
            QTest::wheelEvent(window.windowHandle(),field->mapTo(&window,field->rect().center()),QPoint(0,120*steps));
        };
        for(QWidget *field:{static_cast<QWidget*>(address),static_cast<QWidget*>(transport)}) {
            QVERIFY(field->isEnabled()&&field->isVisible());
            QCOMPARE(field->focusPolicy(),Qt::StrongFocus);
        }
        address->setValue(5);
        turn(address,1);turn(address,-3);turn(transport,-1);turn(transport,2);
        QCOMPARE(address->value(),5);
        QCOMPARE(transport->currentIndex(),1);
        QVERIFY(!address->hasFocus());
        // Every number and list field in the window is guarded.
        for(QWidget *field:window.findChildren<QWidget*>())
            if(qobject_cast<QAbstractSpinBox*>(field)||qobject_cast<QComboBox*>(field))
                QCOMPARE(field->focusPolicy(),Qt::StrongFocus);
        // The wheel still scrolls the page: over the current-limit field the parameter page moves, the value stays.
        auto *icc=window.findChild<QSpinBox*>("ICC");
        QVERIFY(icc);
        QAbstractScrollArea *area=nullptr;
        for(QWidget *w=icc->parentWidget();w&&!area;w=w->parentWidget())area=qobject_cast<QAbstractScrollArea*>(w);
        QVERIFY(area);
        for(QWidget *w=icc;w;w=w->parentWidget())
            for(auto *tabs:window.findChildren<QTabWidget*>())
                if(tabs->indexOf(w)>=0)tabs->setCurrentWidget(w);
        // Offline the parameter page is greyed out; enable it here so the wheel is really handled.
        for(QWidget *w=icc;w;w=w->parentWidget())w->setEnabled(true);
        window.resize(700,440);
        QTRY_VERIFY(icc->isVisible()&&area->verticalScrollBar()->maximum()>0);
        area->verticalScrollBar()->setValue(0);
        if(auto *page=window.findChild<QScrollArea*>("mainScroll"))page->ensureWidgetVisible(icc);
        QApplication::processEvents();
        QVERIFY(area->viewport()->rect().contains(icc->mapTo(area->viewport(),icc->rect().center())));
        QVERIFY(window.rect().contains(icc->mapTo(&window,icc->rect().center())));
        const int iccBefore=icc->value();
        turn(icc,-2);
        QCOMPARE(icc->value(),iccBefore);
        QVERIFY(area->verticalScrollBar()->value()>0);
        window.close();
        QSettings().setValue("connection/type",2); // as below: keep later windows off physical CAN
    }
    void currentRangeFollowsTheMotor() {
        // ICC/ICP go up to the motor's ceiling the device reports (IMAX); 4 A without it.
        Device device;
        MainWindow window;window.show();attach(window,device);
        auto *icc=window.findChild<QSpinBox*>("ICC");auto *icp=window.findChild<QSpinBox*>("ICP");
        QTRY_COMPARE_WITH_TIMEOUT(icc->maximum(),4000,2000);
        QCOMPARE(icp->maximum(),4000);QCOMPARE(icc->value(),800);
        window.findChild<DeviceSession*>()->disconnectPort();
        Device ue9017;ue9017.parameters["IMAX"]="40000";ue9017.parameters["ICC"]="30000";ue9017.parameters["ICP"]="40000";
        attach(window,ue9017);
        QTRY_COMPARE_WITH_TIMEOUT(icp->value(),40000,2000);
        QCOMPARE(icc->value(),30000);QCOMPARE(icc->maximum(),40000);QCOMPARE(icp->maximum(),40000);
        window.findChild<DeviceSession*>()->disconnectPort();
        Device ue6815;ue6815.parameters["IMAX"]="21000";
        attach(window,ue6815);
        QTRY_COMPARE_WITH_TIMEOUT(icp->maximum(),21000,2000);
        QCOMPARE(icc->maximum(),21000);
        window.findChild<DeviceSession*>()->disconnectPort();
    }
    void encoderFreeSpeedNeedsNoEncoder() {
        // No encoder: READY stays 0, so closed-loop speed cannot start, but encoder-free speed can.
        Device device;device.encoderFree=true;device.ready=0;
        MainWindow window;window.show();attach(window,device);
        auto *tabs=window.findChild<QTabWidget*>("controlTabs");
        auto *source=window.findChild<QComboBox*>("speedSource");
        auto *speed=window.findChild<QSpinBox*>("targetSpeed");
        auto *send=window.findChild<QPushButton*>("sendMotion");
        QVERIFY(tabs&&source&&speed&&send);
        tabs->setCurrentIndex(1);
        QTRY_VERIFY_WITH_TIMEOUT(source->isVisibleTo(&window),2000);
        QCOMPARE(source->currentIndex(),0);
        QCOMPARE(source->itemText(0),QStringLiteral("编码器闭环"));
        QCOMPARE(source->itemText(1),QStringLiteral("无编码器"));
        QTest::qWait(300);
        QVERIFY(!send->isEnabled());
        source->setCurrentIndex(1);
        QTRY_VERIFY_WITH_TIMEOUT(send->isEnabled(),1000);
        speed->setValue(100);send->click();
        QTRY_VERIFY_WITH_TIMEOUT(device.commands.contains("IFSPEED 100"),1000);
        QVERIFY(!device.commands.contains("SPEED 100"));
        // Running: a new speed may follow, but no closed-loop mode may take it over.
        QTRY_COMPARE_WITH_TIMEOUT(window.findChild<QLabel*>("motorState")->isVisible(),true,500);
        QTRY_VERIFY_WITH_TIMEOUT(send->isEnabled(),1000);
        auto *direction=window.findChild<QComboBox*>("speedDirection");
        QVERIFY(direction);QCOMPARE(direction->itemText(0),QStringLiteral("正转"));
        QCOMPARE(direction->itemText(1),QStringLiteral("反转"));QCOMPARE(speed->minimum(),0);
        direction->setCurrentIndex(1);speed->setValue(60);send->click();
        QTRY_VERIFY_WITH_TIMEOUT(device.commands.contains("IFSPEED -60"),1000);
        source->setCurrentIndex(0);
        QTRY_VERIFY_WITH_TIMEOUT(!send->isEnabled(),1000);
        QVERIFY(!window.findChild<QPushButton*>("holdPosition")->isEnabled());
        window.findChild<QPushButton*>("stopMotor")->click();
        QTRY_VERIFY_WITH_TIMEOUT(device.commands.contains("STOP"),1000);
        QVERIFY(!device.commands.contains("SPEED -60"));
        window.findChild<DeviceSession*>()->disconnectPort();
    }
    void encoderFreeSpeedHiddenOnOlderFirmware() {
        Device device;
        MainWindow window;window.show();
        auto *tabs=window.findChild<QTabWidget*>("controlTabs");
        auto *source=window.findChild<QComboBox*>("speedSource");
        tabs->setCurrentIndex(1);
        QVERIFY(source->isVisibleTo(&window)); // before connecting: offered
        attach(window,device);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("sendMotion")->isEnabled(),2000);
        QVERIFY(!source->isVisibleTo(&window));
        QCOMPARE(source->currentIndex(),0);
        window.findChild<DeviceSession*>()->disconnectPort();
    }
    void transportSettingsRemainIndependent() {
        MainWindow window;window.showPreviewData();
        auto *type=window.findChild<QComboBox*>("transport");
        auto *ports=window.findChild<QComboBox*>("ports");
        auto *node=window.findChild<QSpinBox*>("address");
        auto *channel=window.findChild<QComboBox*>("canChannel");
        ports->clear();ports->addItem("UART test","COM91");
        type->setCurrentIndex(1);node->setValue(42);
        ports->clear();ports->addItem("RS485 test","COM92");
        type->setCurrentIndex(0);node->setValue(7);channel->setCurrentIndex(1);
        ports->clear();ports->addItem("CAN test",3);
        type->setCurrentIndex(1);QCOMPARE(node->value(),42);
        type->setCurrentIndex(0);QCOMPARE(node->value(),7);QCOMPARE(channel->currentIndex(),1);
        window.close();
        QSettings saved;
        QCOMPARE(saved.value("connection/transports/2/endpoint").toString(),QString("COM91"));
        QCOMPARE(saved.value("connection/transports/1/endpoint").toString(),QString("COM92"));
        QCOMPARE(saved.value("connection/transports/0/endpoint").toInt(),3);
        QCOMPARE(saved.value("connection/type").toInt(),0);
        // Keep subsequent windows and tests from enumerating physical CAN hardware.
        saved.setValue("connection/type",2);
    }
    void stopAndDriverCheckWorkWithoutDevice() {
        MainWindow window;window.show();
        auto *stop=window.findChild<QPushButton*>("stopMotor");
        auto *repair=window.findChild<QPushButton*>("connectionRepair");
        auto *message=window.findChild<QLabel*>("message");
        QVERIFY(stop->isEnabled());stop->click();
        QCOMPARE(message->text(),QStringLiteral("未连接设备"));
        QVERIFY(repair->isEnabled());repair->click();
        QVERIFY(message->text().startsWith(QStringLiteral("驱动检查：")));
        QVERIFY(window.findChild<QPlainTextEdit*>("communicationLog")->toPlainText().contains(message->text()));
    }
    void canUsesSingleChannelAdapter() {
        QSettings().setValue("connection/type",int(DeviceSession::Transport::Can));
        MainWindow window;window.show();
        auto *ports=window.findChild<QComboBox*>("ports");
        QCOMPARE(window.findChild<QComboBox*>("transport")->currentIndex(),0);
        QVERIFY(!window.findChild<QComboBox*>("canChannel")->isVisible());
        QVERIFY(!window.findChild<QLabel*>("channelLabel")->isVisible());
        QCOMPARE(window.findChild<QLabel*>("baud")->text(),QStringLiteral("500 kbit/s"));
        QCOMPARE(window.findChild<QSpinBox*>("address")->maximum(),127);
        for(int i=0;i<ports->count();++i)
            QVERIFY(ports->itemData(i).isValid()?ports->itemText(i).contains("CANable"):ports->itemText(i)==QStringLiteral("未发现 CAN 适配器"));
        window.close();QSettings().setValue("connection/type",int(DeviceSession::Transport::TextUart));
    }
    void communicationCheckAtLowVoltageIsReadOnly() {
        Device device;device.busMv=4000;device.ready=0;
        MainWindow window;window.resize(780,600);window.show();attach(window,device);
        auto *check=window.findChild<QPushButton*>("checkCommunication");
        auto *scroll=window.findChild<QScrollArea*>("mainScroll");
        QTRY_VERIFY_WITH_TIMEOUT(check->isEnabled(),1000);
        QVERIFY(window.findChild<QLabel*>("motorState")->text().contains(QStringLiteral("电源未就绪")));
        QVERIFY(window.findChild<QPushButton*>("applyParameters")->isEnabled());
        for(const auto name:{"homePosition","holdPosition","sendMotion"}) {
            auto *button=window.findChild<QPushButton*>(name);
            QVERIFY(button);QVERIFY(!button->isEnabled());
        }
        const auto reads=device.allCommands.count("PARAMS");
        scroll->ensureWidgetVisible(check);check->setFocus();QTest::qWait(30);
        const auto before=scroll->verticalScrollBar()->value();
        check->click();
        QTRY_VERIFY_WITH_TIMEOUT(device.allCommands.count("PARAMS")>reads,1000);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QLabel*>("message")->text().contains(QStringLiteral("通信正常")),1000);
        QVERIFY(device.commands.isEmpty());
        QCOMPARE(scroll->verticalScrollBar()->value(),before);
        QCOMPARE(scroll->horizontalScrollBar()->maximum(),0);
        QVERIFY(!window.findChild<QLabel*>("linkDetails")->wordWrap());
        window.findChild<DeviceSession*>()->disconnectPort();
        QVERIFY(!check->isEnabled());
    }
    void saveRequiresReadbackAndAllowsDuplicateSequence() {
        Device device;MainWindow window;attach(window,device);
        auto *save=window.findChild<QPushButton*>("saveParameters");
        QTRY_VERIFY_WITH_TIMEOUT(save->isEnabled(),1000);
        window.findChild<QSpinBox*>("SKP")->setValue(3000);
        save->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),8,2000);
        QTRY_VERIFY_WITH_TIMEOUT(save->isEnabled(),1000);
        QCOMPARE(device.commands.last(),QByteArray("PARAMSAVE"));
        QCOMPARE(window.findChild<QLabel*>("parameterStore")->text(),QStringLiteral("已保存 · 序号 7 · 与当前值一致"));
        QCOMPARE(window.findChild<QSpinBox*>("SKP")->value(),3000);
        const auto shots=qEnvironmentVariable("JOINT_UI_CAPTURE");
        if(!shots.isEmpty()) {
            QDir().mkpath(shots); window.resize(1232,888); window.show();
            auto *tabs=window.findChild<QTabWidget*>("parameterTabs");
            auto *user=window.findChild<QTabWidget*>("userParameterTabs");
            for(int i=0;i<user->count();++i) {
                user->setCurrentIndex(i); QTest::qWait(50);
                QVERIFY(window.grab().save(shots+QString("/user-%1.png").arg(i)));
            }
            for(int i=1;i<tabs->count();++i) {
                tabs->setCurrentIndex(i); QTest::qWait(50);
                QVERIFY(window.grab().save(shots+QString("/parameters-%1.png").arg(i)));
            }
        }
    }
    void failedWriteStopsBatch_data() {
        QTest::addColumn<bool>("refuse");QTest::newRow("device-refuses")<<true;QTest::newRow("wrong-readback")<<false;
    }
    void failedWriteStopsBatch() {
        QFETCH(bool,refuse);Device device;device.refuseTune=refuse;device.mismatchTune=!refuse;
        MainWindow window;attach(window,device);auto *apply=window.findChild<QPushButton*>("applyParameters");
        QTRY_VERIFY_WITH_TIMEOUT(apply->isEnabled(),1000);
        window.findChild<QSpinBox*>("SKP")->setValue(3000);apply->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),2,1000);
        QTRY_VERIFY_WITH_TIMEOUT(apply->isEnabled(),1000);
        QTest::qWait(150);QCOMPARE(device.commands.size(),2);
        QCOMPARE(device.commands.last(),QByteArray("TUNE 3000 5000 40 20"));
        const auto labels=window.findChildren<QLabel*>();
        QVERIFY(std::any_of(labels.cbegin(),labels.cend(),[](QLabel *label){return label->text().contains(QStringLiteral("请重新读取"));}));
    }
    void invalidSaveLimitsNeverWrite() {
        Device device;MainWindow window;attach(window,device);auto *save=window.findChild<QPushButton*>("saveParameters");
        QTRY_VERIFY_WITH_TIMEOUT(save->isEnabled(),1000);
        window.findChild<QCheckBox*>("PLIM")->setChecked(true);
        window.findChild<QSpinBox*>("PMIN")->setValue(1);window.findChild<QSpinBox*>("PMAX")->setValue(100);
        save->click();QTest::qWait(100);QVERIFY(device.commands.isEmpty());
    }
    void finalReadbackMustStillMatchEarlierSteps() {
        Device device;device.lateMismatch=true;MainWindow window;attach(window,device);
        auto *apply=window.findChild<QPushButton*>("applyParameters");
        QTRY_VERIFY_WITH_TIMEOUT(apply->isEnabled(),1000);
        window.findChild<QSpinBox*>("SKP")->setValue(3000);apply->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),7,1500);
        QTRY_VERIFY_WITH_TIMEOUT(apply->isEnabled(),1000);
        const auto labels=window.findChildren<QLabel*>();
        QVERIFY(std::any_of(labels.cbegin(),labels.cend(),[](QLabel *label){return label->text().contains(QStringLiteral("请重新读取"));}));
    }
    void oldFirmwareCanApplyButCannotSave() {
        Device device;device.oldFirmware=true;MainWindow window;attach(window,device);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("applyParameters")->isEnabled(),1000);
        QVERIFY(!window.findChild<QPushButton*>("saveParameters")->isEnabled());
        QVERIFY(!window.findChild<QPushButton*>("downloadProfile")->isEnabled());
    }
    void profileSavesCalibrationBeforeCommissioning() {
        Device device;device.parameters["CAL"]="1";device.parameters["E0"]="1234";
        MainWindow window;attach(window,device);
        auto *download=window.findChild<QPushButton*>("downloadProfile");
        QTRY_VERIFY_WITH_TIMEOUT(download->isEnabled(),1000);
        download->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),9,2500);
        QTRY_VERIFY_WITH_TIMEOUT(download->isEnabled(),1000);
        QCOMPARE(device.commands.at(7),QByteArray("CALSAVE"));
        QCOMPARE(device.commands.last(),QByteArray("PROFILESAVE"));
        QCOMPARE(device.parameters.value("PROFILE"),QStringLiteral("1"));
        QVERIFY(window.findChild<QLabel*>("message")->text().contains(QStringLiteral("已固化")));
    }
    void displayGearNeverSendsCommands() {
        Device device;MainWindow window;attach(window,device);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("applyParameters")->isEnabled(),1000);
        const auto before=device.commands;
        auto *gear=window.findChild<QDoubleSpinBox*>("displayGear");
        QVERIFY(gear->isEnabled());gear->setValue(36);QTest::qWait(100);
        QCOMPARE(device.commands,before);
        QCOMPARE(device.parameters.value("GEAR"),QStringLiteral("6"));
        QCOMPARE(window.findChild<QLabel*>("output")->text(),QStringLiteral("0.000 rpm"));
    }
    void responsiveStopRemainsVisible() {
        MainWindow window;window.show();
        auto *stop=window.findChild<QPushButton*>("stopMotor");
        auto *scroll=window.findChild<QScrollArea*>("mainScroll");
        auto *charts=window.findChild<QGridLayout*>("chartGrid");
        for(const auto size:{QSize(1060,720),QSize(900,650),QSize(780,600),QSize(640,440),QSize(1060,720)}) {
            window.resize(size);QTest::qWait(60);
            const QRect stopRect(stop->mapTo(&window,QPoint()),stop->size());
            QVERIFY2(window.rect().contains(stopRect),qPrintable(QString("STOP clipped at %1x%2").arg(size.width()).arg(size.height())));
            QVERIFY(stop->isVisible());
            QVERIFY(stopRect.top()>=scroll->geometry().bottom());
            QCOMPARE(scroll->horizontalScrollBar()->maximum(),0);
            int row,column,rowSpan,columnSpan;
            charts->getItemPosition(charts->indexOf(window.findChild<QWidget*>("currentCard")),&row,&column,&rowSpan,&columnSpan);
            QCOMPARE(column,size.width()>=900?3:size.width()>=780?1:0);
        }
    }
    void motionReadbackDoesNotScrollPage() {
        Device device;MainWindow window;window.resize(1060,720);window.show();attach(window,device);
        auto *home=window.findChild<QPushButton*>("homePosition");
        auto *scroll=window.findChild<QScrollArea*>("mainScroll");
        QTRY_VERIFY_WITH_TIMEOUT(home->isEnabled(),1000);
        scroll->ensureWidgetVisible(home);QTest::qWait(80);
        home->setFocus();QTest::qWait(50);
        const int before=scroll->verticalScrollBar()->value();
        QTest::mouseClick(home,Qt::LeftButton);
        QTRY_VERIFY_WITH_TIMEOUT(device.commands.contains("POSITION 0"),1000);
        QTest::qWait(200);
        QCOMPARE(scroll->verticalScrollBar()->value(),before);
    }
    void outputShaftUsesAccumulatedPositionAndUpdatesImmediately() {
        Device device;device.position=7*16384;device.speed=360000;device.angle=4096;
        device.positionState=" POSAPI=1 POSVALID=1 NVPOS=1";
        MainWindow window;auto *gear=window.findChild<QDoubleSpinBox*>("displayGear");gear->setValue(6);
        auto *card=window.findChild<QWidget*>("angleCard");
        QVERIFY(card->isAncestorOf(gear));
        QVERIFY(card->isAncestorOf(window.findChild<QLabel*>("output")));
        QVERIFY(card->isAncestorOf(window.findChild<QLabel*>("outputPosition")));
        attach(window,device);
        auto *gauge=dynamic_cast<AngleGauge*>(window.findChild<QWidget*>("shaftAngleGauge"));QVERIFY(gauge);
        QTRY_VERIFY_WITH_TIMEOUT(gauge->outputValid(),1000);
        QCOMPARE(gauge->motorAngle(),90.0);QCOMPARE(gauge->outputAngle(),60.0);
        QCOMPARE(window.findChild<QLabel*>("outputPosition")->text(),QStringLiteral("420.000°"));
        const auto before=device.commands;
        gear->setValue(3);QCOMPARE(gauge->outputAngle(),120.0);
        QCOMPARE(window.findChild<QLabel*>("outputPosition")->text(),QStringLiteral("840.000°"));
        QCOMPARE(window.findChild<QLabel*>("output")->text(),QStringLiteral("120.000 rpm"));
        gear->setValue(0.5);QCOMPARE(gauge->outputAngle(),0.0);
        QCOMPARE(window.findChild<QLabel*>("outputPosition")->text(),QStringLiteral("5040.000°"));
        device.position=-7*16384;gear->setValue(6);
        QTRY_COMPARE_WITH_TIMEOUT(gauge->outputAngle(),300.0,1000);
        QCOMPARE(window.findChild<QLabel*>("outputPosition")->text(),QStringLiteral("-420.000°"));
        QCOMPARE(device.commands,before);
        device.positionState=" POSAPI=1 POSVALID=0 NVPOS=4";
        QTRY_VERIFY_WITH_TIMEOUT(!gauge->outputValid(),1000);
        QCOMPARE(gauge->motorAngle(),90.0);
        QCOMPARE(window.findChild<QLabel*>("outputPosition")->text(),QStringLiteral("—"));
        window.findChild<DeviceSession*>()->disconnectPort();gear->setValue(12);
        QVERIFY(!gauge->outputValid());
        QCOMPARE(window.findChild<QLabel*>("outputPosition")->text(),QStringLiteral("—"));
    }
    void invalidRestoredPositionBlocksMotion() {
        Device device;device.positionState=" POSAPI=1 POSVALID=0 NVPOS=4 POSREST=0 PFAIL=0";
        MainWindow window;attach(window,device);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("zeroPosition")->isEnabled(),1000);
        QVERIFY(!window.findChild<QPushButton*>("homePosition")->isEnabled());
        QVERIFY(!window.findChild<QPushButton*>("holdPosition")->isEnabled());
        QVERIFY(window.findChild<QLabel*>("positionNote")->text().contains(QStringLiteral("位置未恢复")));
        QVERIFY(!window.findChild<QLabel*>("positionNote")->isHidden());
        QCOMPARE(window.findChild<QLabel*>("position")->text(),QStringLiteral("位置无效"));
    }
    void positionWithoutMemoryHasNoNote() {
        // Current firmware: no NVPOS/POSREST, the position simply starts at 0.
        Device device;device.positionState=" POSAPI=1 POSVALID=1 PFAIL=0";
        MainWindow window;attach(window,device);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("zeroPosition")->isEnabled(),1000);
        QVERIFY(window.findChild<QPushButton*>("homePosition")->isEnabled());
        QVERIFY(window.findChild<QLabel*>("positionNote")->isHidden());
        QVERIFY(window.findChild<QLabel*>("position")->text().contains(QStringLiteral("°")));
    }
    void armPageNeedsCapability() {
        Device device;MainWindow window;attach(window,device);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("applyParameters")->isEnabled(),1000);
        auto *tabs=window.findChild<QTabWidget*>("controlTabs");
        QCOMPARE(tabs->tabText(3),QStringLiteral("摆臂控制"));
        for(const auto name:{"armLoadMass","armLoadDistance","armSpeed","armTarget","armCalibrate","armMove","armHold"})
            QVERIFY2(!window.findChild<QWidget*>(name)->isEnabled(),name);
        for(const auto name:{"armCalibration","armAngle","armState","armError","armSettle","armMoves"})
            QCOMPARE(window.findChild<QLabel*>(name)->text(),QStringLiteral("—"));
        QVERIFY(device.commands.isEmpty());
    }
    void armPageFollowsDevice() {
        Device device;device.enableArm();device.parameters["ARMLOADG"]="800";device.parameters["ARMLOADMM"]="250";
        MainWindow window;attach(window,device);
        auto *calibrate=window.findChild<QPushButton*>("armCalibrate");
        auto *move=window.findChild<QPushButton*>("armMove");
        QTRY_VERIFY_WITH_TIMEOUT(calibrate->isEnabled(),1000);
        for(const auto name:{"armLoadMass","armLoadDistance","armSpeed","armTarget"})
            QVERIFY2(window.findChild<QWidget*>(name)->isEnabled(),name);
        // Nothing saved on this computer: the page starts from the device's load and sends nothing.
        QCOMPARE(window.findChild<QDoubleSpinBox*>("armLoadMass")->value(),0.8);
        QCOMPARE(window.findChild<QSpinBox*>("armLoadDistance")->value(),250);
        QCOMPARE(QSettings().value("arm/grams").toInt(),800);
        QVERIFY(!move->isEnabled());QVERIFY(!window.findChild<QPushButton*>("armHold")->isEnabled());
        QCOMPARE(window.findChild<QLabel*>("armCalibration")->text(),QStringLiteral("未校准"));
        QCOMPARE(window.findChild<QLabel*>("armAngle")->text(),QStringLiteral("—"));
        QCOMPARE(window.findChild<QLabel*>("armState")->text(),QStringLiteral("关闭"));
        device.armOk=true;
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        QCOMPARE(window.findChild<QLabel*>("armCalibration")->text(),QStringLiteral("已校准"));
        QCOMPARE(window.findChild<QLabel*>("armAngle")->text(),QStringLiteral("12.345°"));
        QCOMPARE(window.findChild<QLabel*>("armError")->text(),QStringLiteral("-0.008°"));
        QCOMPARE(window.findChild<QLabel*>("armSettle")->text(),QStringLiteral("85 ms"));
        QCOMPARE(window.findChild<QLabel*>("armMoves")->text(),QStringLiteral("3 次"));
        QCOMPARE(window.findChild<QSpinBox*>("armSpeed")->maximum(),360); // firmware ARM_VMAX_LIMIT
        QVERIFY(device.commands.isEmpty());
        // The arm page has its own move button and carries no explanatory text.
        auto *tabs=window.findChild<QTabWidget*>("controlTabs");auto *send=window.findChild<QPushButton*>("sendMotion");
        tabs->setCurrentIndex(3);QVERIFY(send->isHidden());
        for(auto *label:tabs->widget(3)->findChildren<QLabel*>()) QVERIFY(label->property("role").toString()!="note");
        tabs->setCurrentIndex(2);QVERIFY(!send->isHidden());
        const auto shots=qEnvironmentVariable("JOINT_UI_CAPTURE");
        if(!shots.isEmpty()) {
            QDir().mkpath(shots);tabs->setCurrentIndex(3);
            for(const auto size:{QSize(1060,720),QSize(1232,888),QSize(780,600),QSize(640,440)}) {
                window.resize(size);window.show();QTest::qWait(150);
                window.findChild<QScrollArea*>("mainScroll")->ensureWidgetVisible(tabs);QTest::qWait(50);
                QVERIFY(window.grab().save(shots+QString("/arm-%1.png").arg(size.width())));
            }
        }
    }
    void armLoadIsRestoredOnceOnConnect() {
        QSettings().setValue("arm/grams",1250);QSettings().setValue("arm/millimeters",300);
        Device device;device.enableArm();
        MainWindow window;attach(window,device);
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"ARMLOAD 1250 300"}),1000);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("armCalibrate")->isEnabled(),1000);
        QTest::qWait(300);
        QCOMPARE(device.commands.size(),1);
        QCOMPARE(window.findChild<QDoubleSpinBox*>("armLoadMass")->value(),1.25);
    }
    void armCalibrationAsksFirst() {
        QSettings().setValue("arm/grams",1250);QSettings().setValue("arm/millimeters",300);
        Device device;device.enableArm();device.parameters["ARMLOADG"]="1250";device.parameters["ARMLOADMM"]="300";
        MainWindow window;QStringList questions;bool answer=false;
        window.setConfirmation([&](const QString &question){questions.append(question);return answer;});
        attach(window,device);
        auto *calibrate=window.findChild<QPushButton*>("armCalibrate");
        QTRY_VERIFY_WITH_TIMEOUT(calibrate->isEnabled(),1000);
        QTest::qWait(150);QVERIFY(device.commands.isEmpty()); // the device already has this load
        window.findChild<QDoubleSpinBox*>("armLoadMass")->setValue(2.0);
        QCOMPARE(QSettings().value("arm/grams").toInt(),2000);
        calibrate->click();QTest::qWait(150);
        QCOMPARE(questions,QStringList{QStringLiteral("摆臂垂直向下了吗？\n校准时会转一整圈，周围不能有障碍。")});
        QVERIFY(device.commands.isEmpty());
        answer=true;calibrate->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"ZEROPOS","ARMLOAD 2000 300","ARMCFG 180 1200 2400 10000 180","ARMCAL"}),1500);
        auto *progress=window.findChild<QProgressBar*>("armCalibrationProgress");
        auto *status=window.findChild<QLabel*>("armCalibration");
        QTRY_VERIFY_WITH_TIMEOUT(!progress->isHidden(),1000);
        QVERIFY(status->isHidden());
        QCOMPARE(window.findChild<QLabel*>("armState")->text(),QStringLiteral("校准中"));
        QCOMPARE(window.findChild<QLabel*>("mode")->text(),QStringLiteral("摆臂"));
        QVERIFY(!calibrate->isEnabled());QVERIFY(!window.findChild<QPushButton*>("armMove")->isEnabled());
        auto *mass=window.findChild<QDoubleSpinBox*>("armLoadMass");
        QVERIFY(!mass->isEnabled());QVERIFY(!window.findChild<QSpinBox*>("armSpeed")->isEnabled());
        QVERIFY(!window.findChild<QSpinBox*>("armDump")->isEnabled());QVERIFY(!window.findChild<QPushButton*>("armSwing")->isEnabled());
        device.armProgress=45;
        QTRY_COMPARE_WITH_TIMEOUT(progress->value(),45,1000);
        const auto shots=qEnvironmentVariable("JOINT_UI_CAPTURE");
        auto *tabs=window.findChild<QTabWidget*>("controlTabs");
        if(!shots.isEmpty()) {
            QDir().mkpath(shots);window.resize(1060,720);window.show();tabs->setCurrentIndex(3);QTest::qWait(150);
            QVERIFY(tabs->grab().save(shots+"/arm-calibrating.png"));
        }
        device.armState=4;device.armFailure=1;
        QTRY_VERIFY_WITH_TIMEOUT(!status->isHidden(),1000);
        QVERIFY(progress->isHidden());
        QCOMPARE(status->text(),QStringLiteral("校准失败：参数不符"));
        if(!shots.isEmpty()) QVERIFY(tabs->grab().save(shots+"/arm-failed.png"));
        QCOMPARE(window.findChild<QLabel*>("armState")->text(),QStringLiteral("关闭"));
        QCOMPARE(questions.size(),2);
        // The arm waits at the bottom with the bridge on: calibrate again without ZEROPOS (needs the bridge
        // off), ARMLOAD (refused now), nor ARMCFG (the device has it already).
        QTRY_VERIFY_WITH_TIMEOUT(calibrate->isEnabled(),1000);
        QVERIFY(!mass->isEnabled());QVERIFY(window.findChild<QSpinBox*>("armSpeed")->isEnabled());
        QVERIFY(window.findChild<QSpinBox*>("armDump")->isEnabled());
        calibrate->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"ZEROPOS","ARMLOAD 2000 300","ARMCFG 180 1200 2400 10000 180","ARMCAL","ARMCAL"}),1500);
        QCOMPARE(questions.size(),3);
        QTRY_COMPARE_WITH_TIMEOUT(window.findChild<QLabel*>("armState")->text(),QStringLiteral("校准中"),1000);
    }
    void armMotionWaitsForReady() {
        // Saving the load to flash drops READY for a moment: ARMCAL waits for it instead of being refused.
        QSettings().setValue("arm/grams",500);QSettings().setValue("arm/millimeters",300);
        Device device;device.enableArm();device.saveBlip=true;
        device.parameters["ARMLOADG"]="500";device.parameters["ARMLOADMM"]="300";
        MainWindow window;window.setConfirmation([](const QString &){return true;});attach(window,device);
        auto *calibrate=window.findChild<QPushButton*>("armCalibrate");
        QTRY_VERIFY_WITH_TIMEOUT(calibrate->isEnabled(),1000);
        window.findChild<QDoubleSpinBox*>("armLoadMass")->setValue(0.8);
        calibrate->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"ZEROPOS","ARMLOAD 800 300","ARMCFG 180 1200 2400 10000 180","ARMCAL"}),3000);
        QTRY_COMPARE_WITH_TIMEOUT(window.findChild<QLabel*>("armState")->text(),QStringLiteral("校准中"),1000);
        QVERIFY(!window.findChild<QLabel*>("message")->text().contains(QStringLiteral("拒绝")));
    }
    void armMotionRetriesLateSave() {
        // The save starts after the readback (READY=1 seen): the refused ARMCAL is tried again.
        QSettings().setValue("arm/grams",500);QSettings().setValue("arm/millimeters",300);
        Device device;device.enableArm();device.saveBlip=true;device.lateSave=true;
        device.parameters["ARMLOADG"]="500";device.parameters["ARMLOADMM"]="300";
        MainWindow window;window.setConfirmation([](const QString &){return true;});attach(window,device);
        auto *calibrate=window.findChild<QPushButton*>("armCalibrate");
        QTRY_VERIFY_WITH_TIMEOUT(calibrate->isEnabled(),1000);
        window.findChild<QDoubleSpinBox*>("armLoadMass")->setValue(0.8);
        calibrate->click();
        QTRY_COMPARE_WITH_TIMEOUT(window.findChild<QLabel*>("armState")->text(),QStringLiteral("校准中"),4000);
        QCOMPARE(device.commands.mid(0,2),(QList<QByteArray>{"ZEROPOS","ARMLOAD 800 300"}));
        QVERIFY(device.commands.count("ARMCAL")>=2);
        QCOMPARE(device.commands.last(),QByteArray("ARMCAL"));
        QVERIFY(!window.findChild<QLabel*>("message")->text().contains(QStringLiteral("拒绝")));
    }
    void armCalibrationAfterReset() {
        // Reset: the model saved on the board is confirmed on connect, before anything else.
        Device device;device.enableArm();device.confirmed=false;
        device.parameters["PROFILE"]="1";device.parameters["ARMLOADG"]="2268";device.parameters["ARMLOADMM"]="600";
        device.positionState=" POSAPI=1 POSVALID=0 NVPOS=0 POSREST=0 PFAIL=0";
        device.positionAfterMotor=" POSAPI=1 POSVALID=1 NVPOS=1 POSREST=1 PFAIL=0";
        QSettings().setValue("arm/grams",2268);QSettings().setValue("arm/millimeters",600);
        MainWindow window;QStringList questions;
        window.setConfirmation([&](const QString &question){questions.append(question);return true;});
        attach(window,device);
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"MOTOR 3"}),1500);
        auto *calibrate=window.findChild<QPushButton*>("armCalibrate");
        QTRY_VERIFY_WITH_TIMEOUT(calibrate->isEnabled(),1000);
        QVERIFY(!window.findChild<QPushButton*>("armMove")->isEnabled());
        calibrate->click();
        // The position came back with the model, still a fresh zero: it may be stale (a repair, a remount).
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"MOTOR 3","ZEROPOS","ARMLOAD 2268 600","ARMCFG 180 1200 2400 10000 180","ARMCAL"}),1500);
        QCOMPARE(questions,QStringList{QStringLiteral("摆臂垂直向下了吗？\n校准时会转一整圈，周围不能有障碍。")});
        QTRY_COMPARE_WITH_TIMEOUT(window.findChild<QLabel*>("armState")->text(),QStringLiteral("校准中"),1000);
    }
    void savedModelConfirmedAfterEveryReset() {
        // The board remembers 86-36 · UE6815: connecting confirms it, so does each later reset.
        Device device;device.confirmed=false;
        device.parameters["PROFILE"]="1";device.parameters["MTYPE"]="4";device.parameters["NVMOTOR"]="4";device.parameters["GEAR"]="36";
        device.positionState=" POSAPI=1 POSVALID=1 NVPOS=1 POSREST=1 PFAIL=0";
        MainWindow window;attach(window,device);
        auto *model=window.findChild<QComboBox*>("motorModel");
        auto *current=window.findChild<QLabel*>("model");
        auto *message=window.findChild<QLabel*>("message");
        auto *send=window.findChild<QPushButton*>("sendMotion");
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"MOTOR 4"}),1500);
        QTRY_COMPARE_WITH_TIMEOUT(current->text(),QStringLiteral("86-36 · 已确认"),1000);
        QCOMPARE(model->currentText(),QStringLiteral("86-36 · UE6815"));
        window.findChild<QTabWidget*>("controlTabs")->setCurrentIndex(1);
        QTRY_VERIFY_WITH_TIMEOUT(send->isEnabled(),1000);
        QVERIFY(!message->text().contains(QStringLiteral("操作已确认")));     // nothing the user did
        device.confirmed=false;                                            // reset
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"MOTOR 4","MOTOR 4"}),1500);
        QTRY_VERIFY_WITH_TIMEOUT(send->isEnabled(),1000);
        // A refused confirmation is not repeated: the model page still offers it.
        device.refuseMotor=true;device.confirmed=false;
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),3,1500);
        const auto n=device.allCommands.count("TELEM");QTRY_VERIFY(device.allCommands.count("TELEM")>=n+5);
        QCOMPARE(device.commands.size(),3);
        QCOMPARE(current->text(),QStringLiteral("86-36 · 待确认"));
        QVERIFY(!send->isEnabled());
        QVERIFY(window.findChild<QPushButton*>("applyModel")->isEnabled());
    }
    void unconfirmedModelStartsBlank() {
        // A new board runs a default model nobody chose: the box is blank, the model page shows.
        Device device;device.confirmed=false;device.parameters["NVPARAM"]="0";device.parameters["NVMOTOR"]="0";
        device.positionState=" POSAPI=1 POSVALID=0 NVPOS=0 POSREST=0 PFAIL=0";
        MainWindow window;attach(window,device);
        auto *model=window.findChild<QComboBox*>("motorModel");
        auto *apply=window.findChild<QPushButton*>("applyModel");
        auto *download=window.findChild<QPushButton*>("downloadProfile");
        auto *zero=window.findChild<QPushButton*>("zeroPosition");
        auto *current=window.findChild<QLabel*>("model");
        auto *tabs=window.findChild<QTabWidget*>("parameterTabs");
        QTRY_COMPARE_WITH_TIMEOUT(current->text(),QStringLiteral("未确认"),1000);
        QCOMPARE(model->currentIndex(),-1);
        QCOMPARE(tabs->currentWidget(),window.findChild<QWidget*>("motorParametersScroll"));
        QVERIFY(model->isEnabled());
        QVERIFY(!apply->isEnabled());QVERIFY(!download->isEnabled());QVERIFY(!zero->isEnabled());
        const auto n=device.allCommands.count("TELEM");QTRY_VERIFY(device.allCommands.count("TELEM")>=n+5);
        QVERIFY(device.commands.isEmpty());                                // nothing confirmed by itself
        model->setCurrentIndex(2);
        QTRY_VERIFY_WITH_TIMEOUT(apply->isEnabled(),1000);QVERIFY(download->isEnabled());
        apply->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"MOTOR 3"}),1000);
        QTRY_COMPARE_WITH_TIMEOUT(current->text(),QStringLiteral("86-6 · 已确认"),1000);
        QCOMPARE(model->currentText(),QStringLiteral("86-6 · UE6815"));
        QTRY_VERIFY_WITH_TIMEOUT(zero->isEnabled(),1000);
        // A reset without a saved model: blank again.
        device.confirmed=false;
        QTRY_COMPARE_WITH_TIMEOUT(model->currentIndex(),-1,1000);
        QCOMPARE(current->text(),QStringLiteral("未确认"));
        QCOMPARE(device.commands.size(),1);
    }
    void armCalibrationRezeroesLostPosition() {
        // The arm fell while unpowered: the position cannot be restored. Hanging down (confirmed) is the new zero.
        Device device;device.enableArm();device.confirmed=false;
        device.parameters["PROFILE"]="1";device.parameters["ARMLOADG"]="2268";device.parameters["ARMLOADMM"]="600";
        device.positionState=" POSAPI=1 POSVALID=0 NVPOS=0 POSREST=0 PFAIL=0";
        device.positionAfterMotor=" POSAPI=1 POSVALID=0 NVPOS=4 POSREST=0 PFAIL=0";
        QSettings().setValue("arm/grams",2268);QSettings().setValue("arm/millimeters",600);
        MainWindow window;bool answer=false;
        window.setConfirmation([&](const QString &){return answer;});
        attach(window,device);
        auto *calibrate=window.findChild<QPushButton*>("armCalibrate");
        QTRY_VERIFY_WITH_TIMEOUT(calibrate->isEnabled(),1000);
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"MOTOR 3"}),1500);   // the saved model
        calibrate->click();QTest::qWait(150);
        QCOMPARE(device.commands,(QList<QByteArray>{"MOTOR 3"})); // "no": nothing moves
        answer=true;calibrate->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"MOTOR 3","ZEROPOS","ARMLOAD 2268 600","ARMCFG 180 1200 2400 10000 180","ARMCAL"}),1500);
        // Already confirmed, position still lost (e.g. a failed restore before): ZEROPOS, then calibrate.
        Device again;again.enableArm();again.parameters["ARMLOADG"]="2268";again.parameters["ARMLOADMM"]="600";
        again.positionState=" POSAPI=1 POSVALID=0 NVPOS=4 POSREST=0 PFAIL=0";again.ready=0;
        MainWindow second;second.setConfirmation([](const QString &){return true;});attach(second,again);
        auto *calibrate2=second.findChild<QPushButton*>("armCalibrate");
        QTRY_VERIFY_WITH_TIMEOUT(calibrate2->isEnabled(),1000);
        calibrate2->click();
        QTRY_COMPARE_WITH_TIMEOUT(again.commands,(QList<QByteArray>{"ZEROPOS","ARMLOAD 2268 600","ARMCFG 180 1200 2400 10000 180","ARMCAL"}),1500);
        // Soft limits on: ZEROPOS would be refused, so there is nothing to start.
        Device limited;limited.enableArm();limited.parameters["PLIM"]="1";
        limited.positionState=" POSAPI=1 POSVALID=0 NVPOS=4 POSREST=0 PFAIL=0";limited.ready=0;
        MainWindow third;third.setConfirmation([](const QString &){return true;});attach(third,limited);
        QTRY_COMPARE_WITH_TIMEOUT(third.findChild<QLabel*>("armState")->text(),QStringLiteral("关闭"),1000);
        QTest::qWait(300);
        QVERIFY(!third.findChild<QPushButton*>("armCalibrate")->isEnabled());
    }
    void armCalibrationNeedsSavedModel() {
        // No model saved on the device (PROFILE=0): the model must be chosen on the parameter page first.
        Device device;device.enableArm();device.confirmed=false;
        MainWindow window;window.setConfirmation([](const QString &){return true;});attach(window,device);
        QTRY_COMPARE_WITH_TIMEOUT(window.findChild<QLabel*>("armState")->text(),QStringLiteral("关闭"),1000);
        QTest::qWait(300);
        QVERIFY(!window.findChild<QPushButton*>("armCalibrate")->isEnabled());
    }
    void armMoveClearsOldDescentLimit() {
        // A device with the old 60 deg/s descent limit: the next move sends ARMCFG (down = top speed;
        // no ARMIMAX: 10 A; no ARMDUMP: no sixth value, older firmware refuses it).
        Device device;device.enableArm();device.armOk=true;device.parameters["ARMVDN"]="60";
        MainWindow window;attach(window,device);
        auto *move=window.findChild<QPushButton*>("armMove");
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        window.findChild<QDoubleSpinBox*>("armTarget")->setValue(30);move->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"ARMCFG 180 1200 2400 10000 180","ARM 30000"}),1500);
    }
    void armMoveWritesSpeedThenTarget() {
        Device device;device.enableArm();device.armOk=true;
        MainWindow window;attach(window,device);
        auto *move=window.findChild<QPushButton*>("armMove");
        auto *target=window.findChild<QDoubleSpinBox*>("armTarget");
        auto *message=window.findChild<QLabel*>("message");
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        auto *speed=window.findChild<QSpinBox*>("armSpeed");
        QCOMPARE(speed->value(),180);
        speed->setValue(90);QCOMPARE(QSettings().value("arm/speed").toInt(),90);
        target->setValue(-45.5);
        QTest::keyClick(target,Qt::Key_Return);
        // ARMCFG keeps the device's acceleration and deceleration; the current is the motor's maximum (10 A without ARMIMAX).
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"ARMCFG 90 1200 2400 10000 90","ARM -45500"}),1500);
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        auto *state=window.findChild<QLabel*>("armState");
        QCOMPARE(state->text(),QStringLiteral("移动中"));
        // A running arm keeps its load; the speed can still change.
        QVERIFY(speed->isEnabled());QVERIFY(!window.findChild<QDoubleSpinBox*>("armLoadMass")->isEnabled());
        window.findChild<QPushButton*>("armHold")->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),3,1000);
        QCOMPARE(device.commands.last(),QByteArray("ARMHOLD"));
        QTRY_COMPARE_WITH_TIMEOUT(state->text(),QStringLiteral("刹车保持"),1000);
        // A new speed while holding: ARMCFG first, then the target.
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        speed->setValue(120);target->setValue(30);move->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.mid(3),(QList<QByteArray>{"ARMCFG 120 1200 2400 10000 120","ARM 30000"}),1500);
        // The global stop lowers the arm under the damping brake, then PWM turns off.
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        window.findChild<QPushButton*>("stopMotor")->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),6,1000);
        QCOMPARE(device.commands.last(),QByteArray("STOP"));
        QTRY_COMPARE_WITH_TIMEOUT(state->text(),QStringLiteral("刹车下放"),1000);
        QCOMPARE(window.findChild<QLabel*>("motorState")->text(),QStringLiteral("刹车下放"));
        QVERIFY(!window.findChild<QPushButton*>("armCalibrate")->isEnabled());
        device.armBridge=0;
        QTRY_COMPARE_WITH_TIMEOUT(state->text(),QStringLiteral("关闭"),1000);
        QCOMPARE(window.findChild<QLabel*>("motorState")->text(),QStringLiteral("电机已失能"));
        // Unchanged speed: only the target is sent.
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        target->setValue(360);move->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),7,1000);
        QCOMPARE(device.commands.last(),QByteArray("ARM 360000"));
        // A refusal is reported in the status line, nothing else is sent.
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        device.armRefusal="ERR ARM CURRENT";target->setValue(-360);
        QTest::keyClick(target,Qt::Key_Enter);
        QTRY_VERIFY_WITH_TIMEOUT(message->text().contains(QStringLiteral("电流余量不足")),1000);
        QCOMPARE(device.commands.last(),QByteArray("ARM -360000"));
        QVERIFY(window.findChild<QPlainTextEdit*>("communicationLog")->toPlainText().contains("ERR ARM CURRENT"));
        QTest::qWait(150);QCOMPARE(device.commands.size(),8);
    }
    void armSwingBetweenTwoAngles() {
        Device device;device.enableArm();device.armOk=true;device.parameters["ARMIMAX"]="17000";device.parameters["ARMDUMP"]="0";
        MainWindow window;attach(window,device);
        auto *swing=window.findChild<QPushButton*>("armSwing");auto *move=window.findChild<QPushButton*>("armMove");
        auto *hold=window.findChild<QPushButton*>("armHold");auto *state=window.findChild<QLabel*>("armState");
        auto *from=window.findChild<QDoubleSpinBox*>("armSwingA");auto *to=window.findChild<QDoubleSpinBox*>("armSwingB");
        auto *dump=window.findChild<QSpinBox*>("armDump");auto *message=window.findChild<QLabel*>("message");
        QVERIFY(swing&&from&&to&&dump);
        // Right below the target row; the dump power right below the top speed.
        auto *form=window.findChild<QFormLayout*>("armControlForm");
        int row=-1,below=-1;QFormLayout::ItemRole role;
        form->getLayoutPosition(window.findChild<QHBoxLayout*>("armTargetRow"),&row,&role);
        form->getLayoutPosition(window.findChild<QHBoxLayout*>("armSwingRow"),&below,&role);QCOMPARE(below,row+1);
        form->getWidgetPosition(window.findChild<QSpinBox*>("armSpeed"),&row,&role);
        form->getWidgetPosition(dump,&below,&role);QCOMPARE(below,row+1);
        QCOMPARE(from->value(),-30.0);QCOMPARE(to->value(),30.0);QCOMPARE(dump->value(),0);
        QCOMPARE(from->decimals(),0);QCOMPARE(to->minimum(),-360.0);QCOMPARE(to->maximum(),360.0);
        QCOMPARE(dump->maximum(),2000);QCOMPARE(dump->singleStep(),10);
        QTRY_VERIFY_WITH_TIMEOUT(swing->isEnabled(),1000);
        // Both ends the same: nothing to swing between (the device would refuse it).
        to->setValue(-30);QVERIFY(!swing->isEnabled());to->setValue(30);QVERIFY(swing->isEnabled());
        // Typed, not yet applied (no Enter): the button follows the text.
        to->setFocus();to->selectAll();QTest::keyClicks(to,"-30");QVERIFY(!swing->isEnabled());
        to->selectAll();QTest::keyClicks(to,"30");QVERIFY(swing->isEnabled());to->interpretText();
        from->setValue(-45);to->setValue(60);dump->setValue(300);
        QCOMPARE(QSettings().value("arm/swingA").toDouble(),-45);QCOMPARE(QSettings().value("arm/swingB").toDouble(),60.0);
        QCOMPARE(QSettings().value("arm/dump").toInt(),300);
        swing->click();
        // ARMCFG first (new dump power; the current is the motor's maximum, ARMIMAX), then the swing.
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"ARMCFG 180 1200 2400 17000 180 300","ARMSWING -45000 60000"}),1500);
        QTRY_COMPARE_WITH_TIMEOUT(state->text(),QStringLiteral("摆动"),1000);
        QTRY_VERIFY_WITH_TIMEOUT(swing->isEnabled()&&move->isEnabled()&&hold->isEnabled(),1000);
        QVERIFY(!window.findChild<QDoubleSpinBox*>("armLoadMass")->isEnabled());QVERIFY(dump->isEnabled());
        QTest::qWait(300);QCOMPARE(device.commands.size(),2);
        // 刹车 ends the swing, as it ends a move.
        hold->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),3,1000);
        QCOMPARE(device.commands.last(),QByteArray("ARMHOLD"));
        QTRY_COMPARE_WITH_TIMEOUT(state->text(),QStringLiteral("刹车保持"),1000);
        // Unchanged settings: only ARMSWING. The global stop ends it too.
        QTRY_VERIFY_WITH_TIMEOUT(swing->isEnabled(),1000);
        swing->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),4,1000);
        QCOMPARE(device.commands.last(),QByteArray("ARMSWING -45000 60000"));
        QTRY_COMPARE_WITH_TIMEOUT(state->text(),QStringLiteral("摆动"),1000);
        QTRY_VERIFY_WITH_TIMEOUT(move->isEnabled(),1000);
        window.findChild<QPushButton*>("stopMotor")->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),5,1000);
        QCOMPARE(device.commands.last(),QByteArray("STOP"));
        QTRY_COMPARE_WITH_TIMEOUT(state->text(),QStringLiteral("刹车下放"),1000);
        device.armBridge=0;
        QTRY_COMPARE_WITH_TIMEOUT(state->text(),QStringLiteral("关闭"),1000);
        // Refused with the ARM strings: reported in the status line.
        QTRY_VERIFY_WITH_TIMEOUT(swing->isEnabled(),1000);
        device.armRefusal="ERR ARM CURRENT";swing->click();
        QTRY_VERIFY_WITH_TIMEOUT(message->text().contains(QStringLiteral("电流余量不足")),1000);
        QCOMPARE(device.commands.last(),QByteArray("ARMSWING -45000 60000"));
        // Remembered on this computer.
        MainWindow again;
        QCOMPARE(again.findChild<QDoubleSpinBox*>("armSwingA")->value(),-45);
        QCOMPARE(again.findChild<QDoubleSpinBox*>("armSwingB")->value(),60.0);
        QCOMPARE(again.findChild<QSpinBox*>("armDump")->value(),300);
    }
    void backlashMeasurement() {
        Device device;device.enableArm();device.armOk=true;device.parameters["ARMIMAX"]="17000";
        MainWindow window;attach(window,device);
        auto *tabs=window.findChild<QTabWidget*>("controlTabs");
        auto *start=window.findChild<QPushButton*>("backlashStart");auto *progress=window.findChild<QProgressBar*>("backlashProgress");
        auto *result=window.findChild<QLabel*>("backlashResult");auto *spread=window.findChild<QLabel*>("backlashSpread");
        auto *status=window.findChild<QLabel*>("backlashStatus");auto *message=window.findChild<QLabel*>("message");
        QCOMPARE(tabs->tabText(4),QStringLiteral("齿隙测量"));
        // Firmware without ARMBL: the page stays, the button cannot start anything.
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("armMove")->isEnabled(),1000);
        QVERIFY(!start->isEnabled());
        device.backlash=true;
        QTRY_VERIFY_WITH_TIMEOUT(start->isEnabled(),1000);
        QCOMPARE(result->text(),QStringLiteral("—"));QCOMPARE(spread->text(),QStringLiteral("—"));
        QVERIFY(progress->isHidden());
        // Its own button; no explanatory text.
        auto *send=window.findChild<QPushButton*>("sendMotion");
        tabs->setCurrentIndex(4);QVERIFY(send->isHidden());
        for(auto *label:tabs->widget(4)->findChildren<QLabel*>()) QVERIFY(label->property("role").toString()!="note");
        start->click();
        // The current the load needs first (the motor's maximum), then the measurement.
        QTRY_COMPARE_WITH_TIMEOUT(device.commands,(QList<QByteArray>{"ARMCFG 180 1200 2400 17000 180","ARMBL"}),1500);
        QTRY_VERIFY_WITH_TIMEOUT(!progress->isHidden(),1000);
        QVERIFY(status->isHidden());QVERIFY(!start->isEnabled());
        QCOMPARE(window.findChild<QLabel*>("armState")->text(),QStringLiteral("齿隙测量"));
        // A move, hold or stop ends it: those stay available.
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("armHold")->isEnabled(),1000);
        device.armProgress=40;
        QTRY_COMPARE_WITH_TIMEOUT(progress->value(),40,1000);
        device.armState=3;device.armBacklash=3012;device.armBacklashSpread=25;device.armBacklashStrokes=6;
        QTRY_COMPARE_WITH_TIMEOUT(result->text(),QStringLiteral("3.012°"),1000);
        QCOMPARE(spread->text(),QStringLiteral("0.025°"));
        QCOMPARE(status->text(),QStringLiteral("已完成 · 6 次"));
        QVERIFY(progress->isHidden()&&!status->isHidden());
        QTRY_VERIFY_WITH_TIMEOUT(start->isEnabled(),1000);
        // Again, then 刹车: aborted, no result.
        start->click();
        QTRY_COMPARE_WITH_TIMEOUT(device.commands.size(),3,1000);
        QCOMPARE(device.commands.last(),QByteArray("ARMBL"));
        QTRY_VERIFY_WITH_TIMEOUT(!progress->isHidden(),1000);
        QCOMPARE(result->text(),QStringLiteral("—"));
        tabs->setCurrentIndex(3);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("armHold")->isEnabled(),1000);
        window.findChild<QPushButton*>("armHold")->click();
        QTRY_COMPARE_WITH_TIMEOUT(status->text(),QStringLiteral("已中止"),1000);
        QCOMPARE(device.commands.last(),QByteArray("ARMHOLD"));
        device.armBacklashFailure=1;
        QTRY_COMPARE_WITH_TIMEOUT(status->text(),QStringLiteral("失败：没碰到齿面"),1000);
        // Refused: too light a load for the teeth to show.
        QTRY_VERIFY_WITH_TIMEOUT(start->isEnabled(),1000);
        device.armRefusal="ERR ARM LOAD";start->click();
        QTRY_VERIFY_WITH_TIMEOUT(message->text().contains(QStringLiteral("重物太轻")),1000);
        // Not calibrated: nothing to start.
        device.armRefusal.clear();device.armOk=false;
        QTRY_COMPARE_WITH_TIMEOUT(status->text(),QStringLiteral("未校准"),1000);
        QVERIFY(!start->isEnabled());
        const auto shots=qEnvironmentVariable("JOINT_UI_CAPTURE");
        if(!shots.isEmpty()) {
            QDir().mkpath(shots);device.armOk=true;tabs->setCurrentIndex(4);
            device.armState=3;device.armBacklash=3012;device.armBacklashSpread=25;device.armBacklashStrokes=6;device.armBacklashFailure=0;
            QTRY_COMPARE_WITH_TIMEOUT(result->text(),QStringLiteral("3.012°"),1000);
            for(const auto size:{QSize(1060,720),QSize(640,440)}) {
                window.resize(size);window.show();QTest::qWait(150);
                window.findChild<QScrollArea*>("mainScroll")->ensureWidgetVisible(tabs);QTest::qWait(50);
                QVERIFY(window.grab().save(shots+QString("/backlash-%1.png").arg(size.width())));
            }
        }
    }
    void powerLossInhibitsMotionAndZero() {
        Device device;device.positionState=" POSAPI=1 POSVALID=1 NVPOS=1 POSREST=1 PFAIL=1";
        MainWindow window;attach(window,device);
        QTRY_VERIFY_WITH_TIMEOUT(window.findChild<QPushButton*>("applyParameters")->isEnabled(),1000);
        QVERIFY(!window.findChild<QPushButton*>("homePosition")->isEnabled());
        QVERIFY(!window.findChild<QPushButton*>("zeroPosition")->isEnabled());
        QVERIFY(window.findChild<QLabel*>("positionNote")->text().contains(QStringLiteral("供电异常")));
        QVERIFY(!window.findChild<QLabel*>("positionNote")->isHidden());
    }
    void firmwareFlashFromTheHeader() {
#ifdef Q_OS_WIN
        QSKIP("the stand-in OpenOCD is a shell script");
#endif
        MainWindow window;
        QStringList questions;
        window.setConfirmation([&](const QString &question){questions.append(question);return true;});
        auto *flash=window.findChild<QPushButton*>("flashFirmware");
        auto *version=window.findChild<QLabel*>("applicationVersion");
        auto *header=window.findChild<QHBoxLayout*>("headingLayout");
        auto *message=window.findChild<QLabel*>("message");
        auto *flasher=window.findChild<FirmwareFlasher*>();
        QVERIFY(flash&&version&&header&&message&&flasher);
        QCOMPARE(header->indexOf(flash),header->indexOf(version)+1);   // top left, after the version
        QCOMPARE(flash->text(),QStringLiteral("烧写固件"));
        QTemporaryDir dir; QVERIFY(dir.isValid());
        flasher->setImage(dir.filePath("missing.hex"));
        flash->click(); QCOMPARE(message->text(),QStringLiteral("此版本没有附带固件"));
        // A stand-in OpenOCD that writes and verifies, and an image inside bank 1.
        QFile tool(dir.filePath("openocd")); QVERIFY(tool.open(QIODevice::WriteOnly));
        tool.write("#!/bin/sh\necho '** Programming Started **'\necho '** Programming Finished **'\n"
                   "echo '** Verify Started **'\necho '** Verified OK **'\n"
                   "head -c 12288 /dev/zero > before.bin\nhead -c 12288 /dev/zero > after.bin\nexit 0\n");
        tool.close(); QVERIFY(tool.setPermissions(QFile::ReadOwner|QFile::WriteOwner|QFile::ExeOwner));
        QFile hex(dir.filePath("foc_joint.hex")); QVERIFY(hex.open(QIODevice::WriteOnly));
        hex.write(":020000040800F2\n:0400000000100020CC\n:00000001FF\n"); hex.close();
        flasher->setProgram(tool.fileName()); flasher->setImage(hex.fileName());
        Device device; device.enableArm(); device.armBridge=2;
        device.positionState=" POSAPI=1 POSVALID=1 NVPOS=1";
        // A few telemetry replies after each change of the device.
        const auto settle=[&device]{ const auto n=device.allCommands.count("TELEM"); QTRY_VERIFY(device.allCommands.count("TELEM")>=n+3); };
        attach(window,device); settle();
        // Halting the controller would drop the held arm; a position not saved yet would be lost.
        flash->click(); QCOMPARE(message->text(),QStringLiteral("请先停机再烧写固件")); QVERIFY(questions.isEmpty());
        device.armBridge=0; device.positionState=" POSAPI=1 POSVALID=1 NVPOS=2";
        settle();
        flash->click(); QCOMPARE(message->text(),QStringLiteral("位置尚未保存，请稍候再烧写")); QVERIFY(questions.isEmpty());
        device.positionState=" POSAPI=1 POSVALID=1 NVPOS=1";
        settle();
        flash->click();
        QCOMPARE(questions.size(),1); QVERIFY(questions.first().contains(QStringLiteral("控制器会重启")));
        QCOMPARE(window.findChild<QPushButton*>("connectDevice")->text(),QStringLiteral("连接设备")); // closed while writing
        QTRY_COMPARE(message->text(),QStringLiteral("固件已烧写并校验"));
        QCOMPARE(flash->text(),QStringLiteral("烧写固件"));
        // The controller starts again with its saved model, not confirmed: the one confirmed
        // before the flash is confirmed again (same motor, no power cycle in between).
        Device again; again.enableArm(); again.confirmed=false; again.positionState=device.positionState;
        attach(window,again);
        QTRY_VERIFY(again.commands.contains("MOTOR 3"));
        QVERIFY(again.confirmed);
        // The result stays readable after the reconnect and the model confirmation.
        const auto t=again.allCommands.count("TELEM"); QTRY_VERIFY(again.allCommands.count("TELEM")>=t+3);
        QCOMPARE(message->text(),QStringLiteral("固件已烧写并校验"));
        // Later (or after a failed flash) a reconnect leaves the model to the user.
        Device later; later.enableArm(); later.confirmed=false; later.positionState=device.positionState;
        window.findChild<QPushButton*>("connectDevice")->click();     // disconnect
        attach(window,later);
        const auto n=later.allCommands.count("TELEM"); QTRY_VERIFY(later.allCommands.count("TELEM")>=n+5);
        QVERIFY(!later.commands.contains("MOTOR 3"));
        // Flashed while connected to one joint, reconnected to another: its model is its own.
        later.confirmed=true;
        const auto k=later.allCommands.count("TELEM"); QTRY_VERIFY(later.allCommands.count("TELEM")>=k+3);
        flash->click(); QTRY_COMPARE(message->text(),QStringLiteral("固件已烧写并校验"));
        Device other; other.enableArm(); other.confirmed=false; other.uid="0011223344556677AABBCCDD";
        other.positionState=device.positionState;
        attach(window,other);
        const auto m=other.allCommands.count("TELEM"); QTRY_VERIFY(other.allCommands.count("TELEM")>=m+5);
        QVERIFY(!other.commands.contains("MOTOR 3"));
    }
    void flashStartCancelsPendingReconnect() {
#ifdef Q_OS_WIN
        QSKIP("the stand-in OpenOCD is a shell script");
#endif
        MainWindow window;
        window.setConfirmation([](const QString &){return true;});
        auto *session=window.findChild<DeviceSession*>();
        auto *can=window.findChild<CanSession*>();
        auto *flasher=window.findChild<FirmwareFlasher*>();
        auto *flash=window.findChild<QPushButton*>("flashFirmware");
        QVERIFY(session&&can&&flasher&&flash);
        QTemporaryDir dir; QVERIFY(dir.isValid());
        QFile tool(dir.filePath("openocd")); QVERIFY(tool.open(QIODevice::WriteOnly));
        tool.write("#!/bin/sh\necho '** Programming Started **'\necho '** Programming Finished **'\n"
                   "echo '** Verify Started **'\necho '** Verified OK **'\n"
                   "head -c 12288 /dev/zero > before.bin\nhead -c 12288 /dev/zero > after.bin\nexit 0\n");
        tool.close(); QVERIFY(tool.setPermissions(QFile::ReadOwner|QFile::WriteOwner|QFile::ExeOwner));
        QFile hex(dir.filePath("foc_joint.hex")); QVERIFY(hex.open(QIODevice::WriteOnly));
        hex.write(":020000040800F2\n:0400000000100020CC\n:00000001FF\n"); hex.close();
        flasher->setProgram(tool.fileName()); flasher->setImage(hex.fileName());
        FakeCanable adapter; JointBus bus; int opens=0;
        CanSession::ReconnectHooks hooks; hooks.delayMs=1500;
        hooks.openBus=[&](SlcanBus &slcan,const QString &){++opens;bus.attach(adapter);return slcan.openDevice(&adapter);};
        can->setReconnectHooks(hooks);
        QSignalSpy reconnecting(session,&DeviceSession::reconnecting);
        QVERIFY(session->openCan(QStringLiteral("ttyACM1"),7));
        QTRY_VERIFY_WITH_TIMEOUT(session->fresh()&&!session->busy(),5000);
        bus.lost=true;                       // the link drops: a reconnect starts waiting
        QTRY_VERIFY_WITH_TIMEOUT(!reconnecting.isEmpty(),5000);
        QVERIFY(!session->isOpen());
        flash->click();
        QTRY_COMPARE_WITH_TIMEOUT(window.findChild<QLabel*>("message")->text(),QStringLiteral("固件已烧写并校验"),5000);
        QCOMPARE(reconnecting.last().at(0).toInt(),0);   // cancelled
        QTest::qWait(1800);                  // past the reconnect delay
        QCOMPARE(opens,1);                   // the adapter stayed closed during and after the flash
    }
};
QTEST_MAIN(ParameterWindowTest)
#include "tst_parameterwindow.moc"
