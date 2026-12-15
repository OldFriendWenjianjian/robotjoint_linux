#include "protocol.h"
#include <QStringList>

namespace JointProtocol {
quint16 crc16(const QByteArray &data)
{
    quint16 crc = 0xffff;
    for (unsigned char byte : data) {
        crc ^= byte;
        for (int b=0; b<8; ++b) crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
    }
    return crc;
}
static quint16 le16(const QByteArray &s, int offset)
{ return quint8(s[offset]) | (quint16(quint8(s[offset+1])) << 8); }
QByteArray encode(quint8 node, quint8 type, quint16 sequence, const QByteArray &payload)
{
    if (node < 1 || node > 247 || (type != 1 && type != 2) || payload.isEmpty() ||
        payload.size() > (type == 1 ? MaxCommand : MaxPayload)) return {};
    QByteArray frame = QByteArray::fromHex("a55a");
    frame.append(char(node)); frame.append(char(type));
    frame.append(char(sequence)); frame.append(char(sequence >> 8));
    frame.append(char(payload.size())); frame.append(char(payload.size() >> 8));
    frame += payload;
    const auto crc = crc16(frame.mid(2));
    frame.append(char(crc)); frame.append(char(crc >> 8));
    return frame;
}
QVector<Frame> Decoder::feed(const QByteArray &bytes)
{
    m_buffer += bytes;
    QVector<Frame> frames;
    for (;;) {
        const auto at = m_buffer.indexOf(QByteArray::fromHex("a55a"));
        if (at < 0) {
            const bool trailing = m_buffer.endsWith(char(0xa5));
            m_buffer = trailing ? QByteArray(1,char(0xa5)) : QByteArray();
            break;
        }
        if (at > 0) m_buffer.remove(0, at);
        if (m_buffer.size() < 8) break;
        const auto size = le16(m_buffer,6);
        if (size < 1 || size > MaxPayload || quint8(m_buffer[2]) < 1 ||
            quint8(m_buffer[2]) > 247 || (m_buffer[3] != 1 && m_buffer[3] != 2)) {
            ++m_errors; m_buffer.remove(0,2); continue;
        }
        if (m_buffer.size() < size + 10) break;
        if (crc16(m_buffer.mid(2,size+6)) != le16(m_buffer,size+8)) {
            ++m_errors; m_buffer.remove(0,2); continue;
        }
        frames.append({quint8(m_buffer[2]),quint8(m_buffer[3]),le16(m_buffer,4),m_buffer.mid(8,size)});
        m_buffer.remove(0,size+10);
    }
    return frames;
}
void Decoder::clear() { m_buffer.clear(); m_errors=0; }
Fields parseFields(const QByteArray &line)
{
    Fields result;
    for (const auto &part : line.trimmed().split(' ')) {
        const auto at = part.indexOf('=');
        if (at > 0 && at+1 < part.size())
            result.insert(QString::fromLatin1(part.left(at)),QString::fromLatin1(part.mid(at+1)));
    }
    return result;
}
bool integer(const Fields &fields, const QString &key, qint64 *value)
{
    bool ok = false;
    const qint64 n = fields.value(key).toLongLong(&ok);
    if (ok && value) *value=n;
    return ok;
}
static bool inRange(const Fields &f,const char *key,qint64 low,qint64 high)
{ qint64 n=0; return integer(f,QString::fromLatin1(key),&n) && n>=low && n<=high; }
bool validInfo(const Fields &f)
{
    if (f.value("API")!="1" || f.value("RS485API")!="1" || f.value("CANAPI")!="1" ||
        f.value("ENCRES")!="16384" || f.value("HW")!="STM32G473" ||
        !inRange(f,"FWVER",0,4294967295LL) || !inRange(f,"NODE",1,247) || !inRange(f,"CANID",1,127)) return false;
    const auto uid=f.value("UID");
    if(uid.size()!=24) return false;
    for(auto ch:uid) if(!QStringLiteral("0123456789ABCDEFabcdef").contains(ch)) return false;
    const auto caps=f.value("CAPS").split(',');
    for(const auto cap:{"TELEM","PARAMS","SPEED","POSITION","CURRENTCFG","TUNE","CALSTORE"})
        if(!caps.contains(QString::fromLatin1(cap))) return false;
    return true;
}
bool validTelemetry(const Fields &f)
{
    const QStringList states={"WAIT","ALIGN","ZERO","DARM","DPROBE","DSET","RUN","VTAL","VTSW","SWAL","SWEEP","FAULT"};
    const QStringList modes={"OFF","SPEED","POSITION","DIRPROBE","OPEN","CURRENT","ARM","IFSPEED"};
    if (f.value("API") != "1" || !states.contains(f.value("ST")) || !modes.contains(f.value("MODE"))) return false;
    for (const auto key : {"MS","EN","MOE","START","FLT","ANG","ENC","SPDm","SPDV","POS","PTGT",
                           "IQ","BUSmV","MOSmC","MOSOK","MTYPE","MCONF","GEAR","RMAX","CANOWN","PLIM","READY"})
        if (!integer(f,QString::fromLatin1(key),nullptr)) return false;
    qint64 angle=0, gear=0, limit=0;
    integer(f,"ANG",&angle); integer(f,"GEAR",&gear); integer(f,"RMAX",&limit);
    for(const auto key:{"EN","MOE","START","ENC","SPDV","MOSOK","MCONF","CANOWN","PLIM","READY"})
        if(!inRange(f,key,0,1)) return false;
    return angle >= 0 && angle < 16384 && (gear==6 || gear==36) && limit>0 && limit<=3570 &&
        inRange(f,"MS",0,4294967295LL) && inRange(f,"MTYPE",1,4) && inRange(f,"FLT",0,4294967295LL) &&
        inRange(f,"PTGT",-1000000000,1000000000) && inRange(f,"BUSmV",0,4294967295LL) &&
        inRange(f,"SPDm",-2147483648LL,2147483647LL) && inRange(f,"IQ",-2147483648LL,2147483647LL) &&
        inRange(f,"MOSmC",-2147483648LL,2147483647LL);
}
bool validParameters(const Fields &f)
{
    for(const auto key:{"API","TAPI","CAPI","NVAPI"}) if(f.value(key)!="1") return false;
    for(const auto key:{"SKP","SKI","PPK","SWIN","ICC","ICP","IPT","IRT","IRATE","IFRATE","IUSED", "NVCAL",
                       "NVE0","MTYPE","MCONF","GEAR","POLES","EDIR","E0","Uoff","Voff","PERF","RMAX","PVEL",
                       "VLIM","SMOD","PLIM","PMIN","PMAX","CANID","NODE","BAUD","CAL","ENCRES"})
        if(!integer(f,QString::fromLatin1(key),nullptr)) return false;
    for(const auto key:{"MCONF","PERF","PLIM","CAL"}) if(!inRange(f,key,0,1)) return false;
    if(!inRange(f,"SKP",500,5000)||!inRange(f,"SKI",0,10000)||!inRange(f,"PPK",4,55)||
       !QStringList{"10","20","40"}.contains(f.value("SWIN"))) return false;
    if(!inRange(f,"ICC",200,40000)||!inRange(f,"ICP",f.value("ICC").toInt(),40000)||
       !inRange(f,"IPT",0,1000)||!inRange(f,"IRT",500,10000)) return false;
    for(const auto key:{"IRATE","IFRATE"})
        if(!inRange(f,key,100,20000)||f.value(key).toInt()%100) return false;
    if(!inRange(f,"MTYPE",1,4)||!inRange(f,"RMAX",1,3570)||!inRange(f,"PVEL",1,f.value("RMAX").toInt())) return false;
    const int type=f.value("MTYPE").toInt();
    if(f.value("GEAR").toInt()!=(type%2?6:36)||f.value("POLES").toInt()!=(type<=2?21:13)) return false;
    if(!QStringList{"-1","1"}.contains(f.value("EDIR"))||f.value("ENCRES")!="16384"||f.value("BAUD")!="115200") return false;
    if(f.contains("CFGAPI")) {
        if(f.value("CFGAPI")!="1"||!inRange(f,"NVPARAM",0,3)||!inRange(f,"NVSEQ",0,4294967295LL)||
           !inRange(f,"NVMOTOR",0,4)||!inRange(f,"CFGDIRTY",0,1)) return false;
        if(f.value("NVPARAM")=="1" && f.value("NVMOTOR")!=f.value("MTYPE")) return false;
    }
    if(f.contains("PROFILEAPI")&&(f.value("PROFILEAPI")!="1"||!inRange(f,"PROFILE",0,1)))return false;
    for(const auto key:{"ENC2","MOSPROT","MOTPROT","BUSPROT","BUSIPROT"})
        if(f.contains(key)&&!inRange(f,key,0,1)) return false;
    for(const auto key:{"BUSUV","BUSOV","MOSTMAX","MOTTMAX","MOSDELAY","CANBAUD"})
        if(f.contains(key)&&!inRange(f,key,0,4294967295LL)) return false;
    return inRange(f,"NVCAL",0,3)&&inRange(f,"NVE0",0,65535)&&inRange(f,"E0",0,16383)&&
        inRange(f,"Uoff",0,4095)&&inRange(f,"Voff",0,4095)&&inRange(f,"IUSED",0,1000)&&
        inRange(f,"VLIM",20,1350)&&inRange(f,"SMOD",40,200)&&inRange(f,"CANID",1,127)&&
        inRange(f,"NODE",1,247)&&inRange(f,"PMIN",-1000000000,1000000000)&&
        inRange(f,"PMAX",-1000000000,1000000000)&&
        (f.value("PLIM")=="0"||f.value("PMIN").toLongLong()<f.value("PMAX").toLongLong());
}
QString faultText(quint32 mask)
{
    if (!mask) return QStringLiteral("无故障");
    const QStringList names={QStringLiteral("硬件关断"),QStringLiteral("编码器"),QStringLiteral("过流"),
        QStringLiteral("校准"),QStringLiteral("堵转"),QStringLiteral("超速"),QStringLiteral("ADC"),
        QStringLiteral("反转"),QStringLiteral("供电"),QStringLiteral("温度"),QStringLiteral("通信超时"),QStringLiteral("位置限位")};
    QStringList active;
    for (int i=0;i<names.size();++i) if (mask & (1u<<i)) active << names[i];
    if (mask & ~0xfffu) active << QStringLiteral("未知位");
    return QStringLiteral("0x%1 · %2").arg(mask,0,16).arg(active.join(QStringLiteral(" / ")));
}
bool hasCapability(const Fields &info, const QString &capability)
{ return info.value(QStringLiteral("CAPS")).split(',').contains(capability); }
bool armTelemetry(const Fields &f, ArmTelemetry *arm)
{
    for (const auto key : {"ARMANG","ARMTGT","ARMVEL","ARMERR"})
        if (!inRange(f,key,-2147483648LL,2147483647LL)) return false;
    if (!inRange(f,"ARMST",Arm::Off,Arm::Backlash) || !inRange(f,"ARMCALP",0,100) || !inRange(f,"ARMOK",0,1) ||
        !inRange(f,"ARMSETMS",0,4294967295LL) || !inRange(f,"ARMN",0,4294967295LL) || !inRange(f,"ARMFAIL",0,255) ||
        (f.contains("ARMBR") && !inRange(f,"ARMBR",Arm::BridgeOff,Arm::Running)) ||
        (f.contains("ARMSW") && !inRange(f,"ARMSW",0,1)) ||
        (f.contains("ARMBL") && (!inRange(f,"ARMBL",-1,2147483647LL) || !inRange(f,"ARMBLSP",-1,2147483647LL) ||
                                 !inRange(f,"ARMBLN",0,255) || !inRange(f,"ARMBLF",0,255)))) return false;
    if (arm) {
        const auto n = [&f](const char *key){ return f.value(QString::fromLatin1(key)).toLongLong(); };
        arm->state = int(n("ARMST")); arm->progress = int(n("ARMCALP")); arm->failure = int(n("ARMFAIL"));
        arm->calibrated = n("ARMOK") == 1;
        arm->angle = n("ARMANG"); arm->target = n("ARMTGT"); arm->velocity = n("ARMVEL");
        arm->error = n("ARMERR"); arm->settleMs = n("ARMSETMS"); arm->moves = n("ARMN");
        arm->bridge = f.contains("ARMBR") ? int(n("ARMBR")) : -1;
        arm->swinging = n("ARMSW") == 1;
        const bool backlash = f.contains("ARMBL");
        arm->backlash = backlash ? n("ARMBL") : -1;
        arm->backlashSpread = backlash ? n("ARMBLSP") : -1;
        arm->backlashStrokes = backlash ? int(n("ARMBLN")) : 0;
        arm->backlashFailure = backlash ? int(n("ARMBLF")) : 0;
    }
    return true;
}
bool armActive(const Fields &f)
{
    return inRange(f,"ARMBR",Arm::Running,Arm::Running) || inRange(f,"ARMST",Arm::Calibrating,Arm::Holding) ||
        inRange(f,"ARMST",Arm::Backlash,Arm::Backlash) || inRange(f,"ARMSW",1,1);
}
bool localMotionActive(const Fields &f)
{
    // Motion started over the text channel: the swing arm, or encoder-free speed (IFSPEED).
    return armActive(f) || f.value("MODE")==QLatin1String("IFSPEED");
}
QString armFailureText(int code)
{
    const QStringList reasons={QString(),QStringLiteral("参数不符"),QStringLiteral("电流不足"),QStringLiteral("转不动"),
        QStringLiteral("已中止"),QStringLiteral("数据不足")};
    return code>0 && code<reasons.size() ? reasons.at(code) : QString();
}
QString armBacklashFailureText(int code)
{
    const QStringList reasons={QString(),QStringLiteral("没碰到齿面"),QStringLiteral("数据不足"),QStringLiteral("已中止")};
    return code>0 && code<reasons.size() ? reasons.at(code) : QString();
}
QByteArray armLoadCommand(qint64 grams, qint64 millimeters)
{
    if (grams < 0 || grams > Arm::LoadGramsLimit || millimeters < 0 || millimeters > Arm::LoadMillimetersLimit) return {};
    return "ARMLOAD " + QByteArray::number(grams) + ' ' + QByteArray::number(millimeters);
}
QByteArray armMoveCommand(qint64 millidegrees)
{
    if (millidegrees < -Arm::TargetLimit || millidegrees > Arm::TargetLimit) return {};
    return "ARM " + QByteArray::number(millidegrees);
}
QByteArray armSwingCommand(qint64 a, qint64 b)
{
    if (a < -Arm::TargetLimit || a > Arm::TargetLimit || b < -Arm::TargetLimit || b > Arm::TargetLimit) return {};
    return "ARMSWING " + QByteArray::number(a) + ' ' + QByteArray::number(b);
}
QByteArray armConfigCommand(qint64 speed, qint64 acceleration, qint64 deceleration, qint64 current, qint64 down, qint64 dump)
{
    // down = 0: no fifth value, the firmware then descends as fast as it climbs (vmax); the
    // regeneration it can burn still limits the descent. dump < 0: no sixth value (0: no dump load);
    // it needs the fifth before it.
    if (speed < Arm::SpeedMinimum || speed > Arm::SpeedLimit ||
        acceleration < Arm::AccelerationMinimum || acceleration > Arm::AccelerationLimit ||
        deceleration < Arm::AccelerationMinimum || deceleration > Arm::AccelerationLimit ||
        current < Arm::CurrentMinimum || current > Arm::CurrentLimit || (down != 0 && (down < 10 || down > speed)) ||
        dump > Arm::DumpLimit || (dump >= 0 && down == 0)) return {};
    auto command = "ARMCFG " + QByteArray::number(speed) + ' ' + QByteArray::number(acceleration) + ' ' +
        QByteArray::number(deceleration) + ' ' + QByteArray::number(current);
    if (down != 0) command += ' ' + QByteArray::number(down);
    if (dump >= 0) command += ' ' + QByteArray::number(dump);
    return command;
}
}
