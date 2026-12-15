#include "serialsession.h"
#include <QStringList>

SerialSession::SerialSession(QObject *parent) : QObject(parent)
{
    m_timer.setInterval(20);
    connect(&m_timer,&QTimer::timeout,this,&SerialSession::tick);
    connect(&m_port,&QSerialPort::errorOccurred,this,[this](QSerialPort::SerialPortError e){
        if (!m_closing && isOpen() && e!=QSerialPort::NoError && e!=QSerialPort::TimeoutError)
            fail(QStringLiteral("串口错误：%1").arg(m_port.errorString()));
    });
}
bool SerialSession::openPort(const QString &name,qint32 baud,Transport transport,quint8 node)
{
    disconnectPort();
    m_port.setPortName(name); m_port.setBaudRate(baud);
    m_port.setDataBits(QSerialPort::Data8); m_port.setParity(QSerialPort::NoParity);
    m_port.setStopBits(QSerialPort::OneStop); m_port.setFlowControl(QSerialPort::NoFlowControl);
    if (!m_port.open(QIODevice::ReadWrite)) {
        const auto reason=m_port.error()==QSerialPort::PermissionError?
            QStringLiteral("无权限打开 %1：当前用户须属于 dialout 组（加入后重新登录）").arg(name):
            QStringLiteral("无法打开串口 %1：%2").arg(name,m_port.errorString());
        emit linkError(reason);
        emit logMessage(reason);
        return false;
    }
    m_port.clear();
    attachDevice(&m_port,transport,node);
    return true;
}
void SerialSession::resetState()
{
    m_active={}; m_queue.clear(); m_lines.clear(); m_decoder.clear();
    m_ready=false; m_haveInfo=false; m_haveParameters=false; m_lastTelemetry=-1;
    m_nextPoll=0; m_timeouts=0;
    m_writeTransaction=false; m_needTelemetry=false; m_needParameters=false; m_localMotion=false;
    m_explicitStopPending=false;
}
void SerialSession::attachDevice(QIODevice *device,Transport transport,quint8 node)
{
    if (m_device) disconnectPort();
    resetState(); m_device=device; m_transport=transport; m_node=node;
    m_clock.start();
    m_readConnection=connect(device,&QIODevice::readyRead,this,&SerialSession::readAvailable);
    emit opened(true); emit readyChanged(false); emit countersChanged(0,0);
    m_timer.start(); start({Kind::Info,"INFO",0});
}
bool SerialSession::busy() const
{
    if (m_writeTransaction) return true;
    if (m_active.kind==Kind::Command) return true;
    for (const auto &r:m_queue) if (r.kind==Kind::Command) return true;
    return false;
}
bool SerialSession::fresh() const
{ return m_ready && m_lastTelemetry>=0 && m_clock.elapsed()-m_lastTelemetry<800; }
void SerialSession::stopAndClose()
{
    m_closing=true; m_timer.stop();
    if (m_device) {
        QObject::disconnect(m_readConnection);
        // Close only stops motion initiated by this session, never a read-only CAN monitor.
        if (m_device->isOpen()) {
            if (m_localMotion || m_explicitStopPending) {
                m_device->write(m_transport!=Transport::TextUart ? JointProtocol::encode(m_node,1,++m_sequence,"STOP") : QByteArray("STOP\n"));
                if (m_device==&m_port) m_port.waitForBytesWritten(40);
            }
            m_device->close();
        }
    }
    m_device=nullptr; m_ready=false; m_queue.clear(); m_active={};
    m_writeTransaction=false; m_needTelemetry=false; m_needParameters=false; m_localMotion=false;
    m_explicitStopPending=false;
    emit readyChanged(false); emit busyChanged(false); emit opened(false);
    m_closing=false;
}
void SerialSession::disconnectPort() { if (m_device) stopAndClose(); }
void SerialSession::fail(const QString &reason)
{
    if (m_closing) return;
    emit linkError(reason);
    emit logMessage(reason);
    if (m_active.kind==Kind::Command)
        emit commandFinished(QString::fromLatin1(m_active.text),false,QStringLiteral("未确认执行结果；通信已停止"));
    stopAndClose();
}
void SerialSession::start(Request request)
{
    if (!isOpen()) return;
    request.seq=++m_sequence; m_active=request; m_sentAt=m_clock.elapsed();
    if (request.kind==Kind::Command) {
        m_writeTransaction=true;
        const auto verb=request.text.split(' ').first();
        if (verb=="SPEED"||verb=="START"||verb=="POSITION"||verb=="MOVE"||verb=="HOLD"||
            verb=="ARM"||verb=="ARMCAL"||verb=="ARMHOLD"||verb=="ARMSWING"||verb=="ARMBL"||verb=="IFSPEED") m_localMotion=true;
    }
    const QByteArray bytes=m_transport!=Transport::TextUart ? JointProtocol::encode(m_node,1,request.seq,request.text) : request.text+'\n';
    const auto written=m_device->write(bytes);
    if (written != bytes.size()) { fail(QStringLiteral("串口写入未完成，已停止通信")); return; }
    if (request.kind!=Kind::Telemetry) emit logMessage(QStringLiteral("发送  %1").arg(QString::fromLatin1(request.text)));
    emit busyChanged(busy());
}
void SerialSession::tick()
{
    if (!isOpen()) return;
    const auto now=m_clock.elapsed();
    if (m_active.kind!=Kind::None) {
        if (now-m_sentAt>650) {
            ++m_timeouts; emit countersChanged(m_timeouts,m_decoder.errors());
            emit logMessage(QStringLiteral("应答超时：%1，等待 %2 ms，距上次实时数据 %3 ms，接收坏帧 %4")
                .arg(QString::fromLatin1(m_active.text)).arg(now-m_sentAt)
                .arg(m_lastTelemetry<0 ? -1 : now-m_lastTelemetry).arg(m_decoder.errors()));
            fail(QStringLiteral("设备应答中断，请检查通信接线和供电"));
        }
        return;
    }
    if (m_ready && now-m_lastTelemetry>=800) {
        fail(QStringLiteral("实时数据已过期；已停止通信")); return;
    }
    if (!m_queue.isEmpty()) { start(m_queue.dequeue()); return; }
    if (m_haveInfo && now>=m_nextPoll) { m_nextPoll=now+100; start({Kind::Telemetry,"TELEM",0}); }
}
bool SerialSession::requestCommand(const QByteArray &command)
{
    if (!fresh() || busy() || command.isEmpty() || command.size()>JointProtocol::MaxCommand) return false;
    for (auto c:command) if (c<32 || c>126) return false;
    m_queue.prepend({Kind::Command,command,0}); emit busyChanged(true); tick(); return true;
}
void SerialSession::requestParameters()
{
    if (!m_haveInfo || !isOpen()) return;
    if (m_active.kind==Kind::Parameters) return;
    for (const auto &r:m_queue) if (r.kind==Kind::Parameters) return;
    m_queue.enqueue({Kind::Parameters,"PARAMS",0}); tick();
}
void SerialSession::emergencyStop()
{
    if (!isOpen()) return;
    m_explicitStopPending=true;
    m_queue.clear();
    m_needTelemetry=false; m_needParameters=false;
    if (m_active.kind==Kind::Command && m_active.text=="STOP") return;
    m_queue.prepend({Kind::Command,"STOP",0}); emit busyChanged(true); tick();
}
void SerialSession::readAvailable()
{
    if (!m_device) return;
    const auto bytes=m_device->readAll();
    if (m_transport!=Transport::TextUart) {
        const auto frames=m_decoder.feed(bytes);
        emit countersChanged(m_timeouts,m_decoder.errors());
        for (const auto &frame:frames) {
            if (m_active.kind==Kind::None || frame.type!=2 || frame.node!=m_node || frame.sequence!=m_active.seq) continue;
            consumeReply(frame.payload,true);
        }
    } else {
        m_lines+=bytes;
        if (m_lines.size()>16384) { fail(QStringLiteral("串口接收行过长")); return; }
        qsizetype at;
        while (isOpen() && (at=m_lines.indexOf('\n'))>=0) {
            const QByteArray line=m_lines.left(at).trimmed(); m_lines.remove(0,at+1);
            consumeReply(line,false);
        }
    }
}
void SerialSession::consumeReply(const QByteArray &payload,bool framed)
{
    for (auto line:payload.split('\n')) {
        line=line.trimmed();
        if (line.isEmpty()) continue;
        // This exact H1 line comes from the startup state machine, not a request reply.
        if (!framed && line=="ERR ALIGNMENT NOT STABLE") {
            emit logMessage(QStringLiteral("设备事件  %1").arg(QString::fromLatin1(line)));
            continue;
        }
        if (m_active.kind==Kind::None) continue;
        if (line.startsWith("ERR ")) { complete(line,false); return; }
        QByteArray expected;
        switch(m_active.kind) {
        case Kind::Info: expected="INFO "; break;
        case Kind::Telemetry: expected="TELEM "; break;
        case Kind::Parameters: expected="PARAMS "; break;
        case Kind::Command: {
            auto verb=m_active.text.split(' ').first();
            if (verb=="MOVE" || verb=="HOLD") verb="POSITION";
            if (verb=="RESET") verb="RESETTING";
            // ARMLOG and ARMBLLOG answer with their record line, not with an OK line.
            expected=verb=="ARMLOG"||verb=="ARMBLLOG" ? verb : "OK "+verb;
            break;
        }
        default: return;
        }
        const bool matches=line.startsWith(expected) && (m_active.kind!=Kind::Command ||
            line.size()==expected.size() || line[expected.size()]==' ' || line[expected.size()]=='=');
        if (matches) { complete(line,true); return; }
    }
    if (framed) fail(QStringLiteral("设备应答与请求不匹配，已停止通信"));
}
void SerialSession::complete(const QByteArray &line,bool ok)
{
    const auto request=m_active; m_active={};
    if (request.kind!=Kind::Telemetry || !ok) emit logMessage(QStringLiteral("接收  %1").arg(QString::fromLatin1(line)));
    if (!ok && request.kind!=Kind::Command) {
        fail(QStringLiteral("设备读取失败，请检查固件是否匹配")); return;
    }
    const auto fields=JointProtocol::parseFields(line);
    if (request.kind==Kind::Info) {
        if (!JointProtocol::validInfo(fields)) {
            fail(QStringLiteral("设备协议不兼容，请使用匹配的固件")); return;
        }
        m_haveInfo=true; emit infoReceived(fields);
        m_queue.enqueue({Kind::Parameters,"PARAMS",0});
    } else if (request.kind==Kind::Parameters) {
        if (!JointProtocol::validParameters(fields)) { fail(QStringLiteral("参数字段缺失或超出允许范围")); return; }
        m_haveParameters=true; emit parametersReceived(fields);
        m_needParameters=false;
    } else if (request.kind==Kind::Telemetry) {
        if (!JointProtocol::validTelemetry(fields)) { fail(QStringLiteral("遥测字段缺失或数值无效")); return; }
        m_lastTelemetry=m_clock.elapsed();
        m_needTelemetry=false;
        if (fields.value("CANOWN")=="1" || (fields.value("ST")=="WAIT" && fields.value("EN")=="0" &&
            fields.value("MOE")=="0" && fields.value("START")=="0")) m_localMotion=false;
        if (!m_ready && m_haveParameters) { m_ready=true; emit readyChanged(true); }
        emit telemetryReceived(fields);
    } else if (request.kind==Kind::Command) {
        if (ok && request.text=="STOP") m_explicitStopPending=false;
        emit commandFinished(QString::fromLatin1(request.text),ok,QString::fromLatin1(line));
        // "OK RESETTING SOFT": the device cleared a communication fault without resetting, the link stays.
        if (ok && request.text=="RESET" && !line.endsWith(" SOFT")) {
            emit logMessage(QStringLiteral("设备复位已确认；重新连接后需再次确认电机型号"));
            stopAndClose(); return;
        }
        // An ACK confirms command acceptance; only a fresh telemetry sample confirms motor state.
        m_nextPoll=0;
        m_needTelemetry=true;
        m_needParameters=true;
        // Coalesce obsolete readbacks while preserving a queued explicit STOP.
        bool stopQueued=false;
        for (const auto &r:m_queue) if (r.kind==Kind::Command && r.text=="STOP") stopQueued=true;
        m_queue.clear();
        if (stopQueued) m_queue.enqueue({Kind::Command,"STOP",0});
        m_queue.enqueue({Kind::Telemetry,"TELEM",0});
        m_queue.enqueue({Kind::Parameters,"PARAMS",0});
    }
    if (request.kind!=Kind::Command && !m_needTelemetry && !m_needParameters) m_writeTransaction=false;
    emit busyChanged(busy());
}
