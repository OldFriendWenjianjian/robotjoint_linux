#include "firmwareflasher.h"
#include <QDir>
#include <QFile>
#include <QRegularExpression>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QTimer>

FirmwareFlasher::FirmwareFlasher(QObject *parent) : QObject(parent)
{
    m_deadline=new QTimer(this); m_deadline->setSingleShot(true);
    connect(m_deadline,&QTimer::timeout,this,[this]{ if(m_process){ m_timedOut=true; m_process->kill(); } });
    // OpenOCD says nothing while it writes (5-10 s): the bar keeps moving meanwhile.
    m_creep=new QTimer(this); m_creep->setInterval(250);
    connect(m_creep,&QTimer::timeout,this,[this]{ if(m_writing && m_percent<72) advance(m_percent+1); });
}

FirmwareFlasher::~FirmwareFlasher()
{
    if(m_process){ m_process->disconnect(this); m_process->kill(); m_process->waitForFinished(2000); }
}

bool FirmwareFlasher::imageInBank1(const QByteArray &hex,QString *error)
{
    const auto bad=[error](const QString &why){ if(error) *error=why; return false; };
    quint64 base=0, bytes=0;
    bool end=false;
    for(QByteArray line:hex.split('\n')) {
        line=line.trimmed();
        if(line.isEmpty()) continue;
        if(end) return bad(QStringLiteral("结束记录之后还有数据"));
        const QByteArray digits=line.mid(1);
        const QByteArray raw=QByteArray::fromHex(digits);
        if(line.at(0)!=':' || digits.size()<10 || raw.toHex().compare(digits,Qt::CaseInsensitive)!=0)
            return bad(QStringLiteral("不是 Intel HEX"));
        const int count=quint8(raw.at(0));
        if(raw.size()!=count+5) return bad(QStringLiteral("记录长度错误"));
        quint8 sum=0;
        for(char c:raw) sum=quint8(sum+quint8(c));
        if(sum!=0) return bad(QStringLiteral("校验和错误"));
        const quint32 offset=(quint32(quint8(raw.at(1)))<<8)|quint8(raw.at(2));
        const auto word=[&raw]{ return (quint32(quint8(raw.at(4)))<<8)|quint8(raw.at(5)); };
        switch(quint8(raw.at(3))) {
        case 0x00: {
            const quint64 from=base+offset, to=from+quint64(count);
            if(from<FlashStart || to>Bank1End) return bad(QStringLiteral("数据超出 0x08000000–0x0803FFFF"));
            bytes+=quint64(count);
            break;
        }
        case 0x01: end=true; break;
        case 0x02: if(count!=2) return bad(QStringLiteral("记录长度错误")); base=quint64(word())<<4; break;
        case 0x04: if(count!=2) return bad(QStringLiteral("记录长度错误")); base=quint64(word())<<16; break;
        case 0x03: case 0x05: break;   // start address
        default: return bad(QStringLiteral("未知记录类型"));
        }
    }
    if(!end || bytes==0) return bad(QStringLiteral("固件为空或不完整"));
    return true;
}

bool FirmwareFlasher::available() const { return QFile::exists(m_image); }

void FirmwareFlasher::start()
{
    if(m_process) return;
    m_output.clear(); m_partial.clear(); m_percent=0; m_dumps=0; m_writing=false; m_timedOut=false;
    QFile in(m_image);
    if(!in.open(QIODevice::ReadOnly)){ emit finished(false,QStringLiteral("没有配套固件")); return; }
    const QByteArray hex=in.readAll();
    QString why;
    if(!imageInBank1(hex,&why)){ emit finished(false,QStringLiteral("配套固件不可用：%1").arg(why)); return; }
    const QString program=m_program.isEmpty()?QStandardPaths::findExecutable(QStringLiteral("openocd")):m_program;
    if(program.isEmpty()){ emit finished(false,QStringLiteral("未找到 OpenOCD")); return; }
    m_dir=std::make_unique<QTemporaryDir>();
    QFile image(m_dir->filePath(QStringLiteral("foc_joint.hex"))), script(m_dir->filePath(QStringLiteral("flash.tcl")));
    if(!m_dir->isValid() || !image.open(QIODevice::WriteOnly) || image.write(hex)!=hex.size() ||
       !script.open(QIODevice::WriteOnly)) {
        m_dir.reset(); emit finished(false,QStringLiteral("无法写临时文件")); return;
    }
    image.close();
    // Relative names: OpenOCD runs in the temporary directory (no quoting of user paths).
    const QByteArray reserved=QByteArray("0x")+QByteArray::number(ReservedStart,16)+" 0x"+QByteArray::number(ReservedSize,16);
    // The J-Link may sit on another board than the one connected: flash only the connected
    // board (its UID, 0x1FFF7590), and refuse while the J-Link's board drives its motor
    // (TIM1 BDTR.MOE), whatever the connected one reports.
    QByteArray uidCheck;
    static const QRegularExpression uidPattern(QStringLiteral("^[0-9A-Fa-f]{24}$"));
    if(uidPattern.match(m_expectedUid).hasMatch()) {
        const QByteArray uid=m_expectedUid.toLatin1();
        uidCheck="set uid [read_memory 0x1FFF7590 32 3]\n"
                 "if {[lindex $uid 0] != 0x"+uid.mid(0,8)+" || [lindex $uid 1] != 0x"+uid.mid(8,8)+
                 " || [lindex $uid 2] != 0x"+uid.mid(16,8)+"} { echo \"JOINT: other board\"; error \"other board\" }\n";
    }
    script.write("init\n"+uidCheck+
                 "if {[read_memory 0x40012C44 32 1] & 0x8000} { echo \"JOINT: motor output enabled\"; error \"motor running\" }\n"
                 "dump_image before.bin "+reserved+"\n"
                 "program foc_joint.hex verify\n"
                 "dump_image after.bin "+reserved+"\n"
                 "reset run\n"
                 "shutdown\n");
    script.close();
    m_process=new QProcess(this);
    m_process->setProcessChannelMode(QProcess::MergedChannels);
    m_process->setWorkingDirectory(m_dir->path());
    connect(m_process,&QProcess::readyRead,this,&FirmwareFlasher::readOutput);
    connect(m_process,&QProcess::finished,this,&FirmwareFlasher::processFinished);
    connect(m_process,&QProcess::errorOccurred,this,[this](QProcess::ProcessError e){
        if(e==QProcess::FailedToStart) finish(false,QStringLiteral("OpenOCD 无法启动"));
    });
    emit progress(0);
    m_deadline->start(m_timeoutMs);
    m_process->start(program,{QStringLiteral("-f"),QStringLiteral("interface/jlink.cfg"),
                              QStringLiteral("-c"),QStringLiteral("transport select swd"),
                              QStringLiteral("-f"),QStringLiteral("target/stm32g4x.cfg"),
                              QStringLiteral("-f"),QStringLiteral("flash.tcl")});
}

void FirmwareFlasher::readOutput()
{
    if(!m_process) return;
    m_partial+=m_process->readAll();
    qsizetype at;
    while((at=m_partial.indexOf('\n'))>=0) {
        const QByteArray line=m_partial.left(at).trimmed();
        m_partial.remove(0,at+1);
        if(!line.isEmpty()) handleLine(line);
    }
}

void FirmwareFlasher::handleLine(const QByteArray &line)
{
    m_output+=line+'\n';
    emit outputLine(QString::fromLocal8Bit(line));
    if(line.contains("J-Link") && line.startsWith("Info")) advance(5);
    else if(line.contains("VTarget")) advance(10);
    else if(line.startsWith("dumped ")) advance(++m_dumps==1?20:95);
    else if(line.contains("** Programming Started **")) { advance(25); m_writing=true; m_creep->start(); }
    else if(line.contains("** Programming Finished **")) { m_writing=false; m_creep->stop(); advance(75); }
    else if(line.contains("** Verify Started **")) advance(80);
    else if(line.contains("** Verified OK **")) advance(90);
}

void FirmwareFlasher::advance(int percent)
{
    if(percent<=m_percent) return;
    m_percent=percent; emit progress(percent);
}

QString FirmwareFlasher::failureText(int exitCode) const
{
    const auto has=[this](const char *text){ return m_output.contains(text); };
    if(m_timedOut) return QStringLiteral("烧写超时");
    if(has("JOINT: other board")) return QStringLiteral("J-Link 接在另一块板子上，不是当前连接的这块");
    if(has("JOINT: motor output enabled")) return QStringLiteral("请先停机再烧写固件");
    if(has("No J-Link device found") || has("No device found") || has("jaylink_open() failed"))
        return QStringLiteral("未检测到 J-Link");
    if(has("Sending data to device timed out") || has("Receiving data from device timed out") ||
       has("transport_write() failed") || has("transport_read() failed") || has("jaylink_get_firmware_version() failed"))
        return QStringLiteral("J-Link 通信超时，请重新插拔");
    if(has("Error connecting DP") || has("init mode failed") || has("Examination failed") ||
       has("Target not examined") || has("unable to connect to the target"))
        return QStringLiteral("J-Link 连不上控制器");
    if(has("Verify Failed") || has("checksum mismatch")) return QStringLiteral("校验失败");
    if(has("Programming Failed") || has("Unable to reset target")) return QStringLiteral("烧写失败");
    if(has("Can't find") || has("couldn't open")) return QStringLiteral("OpenOCD 缺少配置文件");
    return QStringLiteral("烧写失败（OpenOCD 退出码 %1）").arg(exitCode);
}

void FirmwareFlasher::processFinished(int exitCode,QProcess::ExitStatus status)
{
    readOutput();
    if(!m_partial.trimmed().isEmpty()){ handleLine(m_partial.trimmed()); m_partial.clear(); }
    if(status!=QProcess::NormalExit || exitCode!=0 || !m_output.contains("** Verified OK **")) {
        finish(false,failureText(exitCode)); return;
    }
    QFile before(m_dir->filePath(QStringLiteral("before.bin"))), after(m_dir->filePath(QStringLiteral("after.bin")));
    const QByteArray a=before.open(QIODevice::ReadOnly)?before.readAll():QByteArray();
    const QByteArray b=after.open(QIODevice::ReadOnly)?after.readAll():QByteArray();
    if(a.size()!=qsizetype(ReservedSize) || b.size()!=qsizetype(ReservedSize)) {
        finish(false,QStringLiteral("已烧写，但无法核对保留区")); return;
    }
    if(a!=b){ finish(false,QStringLiteral("保留区被改动")); return; }
    advance(100);
    finish(true,QStringLiteral("固件已烧写并校验"));
}

void FirmwareFlasher::finish(bool ok,const QString &message)
{
    if(!m_process) return;
    m_deadline->stop(); m_creep->stop(); m_writing=false;
    m_process->disconnect(this);
    if(m_process->state()!=QProcess::NotRunning){ m_process->kill(); m_process->waitForFinished(2000); }
    m_process->deleteLater(); m_process=nullptr;
    m_dir.reset();
    emit finished(ok,message);
}
