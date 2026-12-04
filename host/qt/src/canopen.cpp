#include "canopen.h"

namespace CanOpen {
namespace {
qint64 divideRounded(qint64 numerator, qint64 denominator)
{
    if (denominator <= 0) return 0;
    return numerator >= 0 ? (numerator + denominator / 2) / denominator
                          : -((-numerator + denominator / 2) / denominator);
}
}

DriveState driveState(quint16 statusword)
{
    switch (statusword & 0x4F) {
    case 0x00: return DriveState::NotReady;
    case 0x40: return DriveState::SwitchOnDisabled;
    case 0x0F: return DriveState::FaultReactionActive;
    case 0x08: return DriveState::Fault;
    default: break;
    }
    switch (statusword & 0x6F) {
    case 0x21: return DriveState::ReadyToSwitchOn;
    case 0x23: return DriveState::SwitchedOn;
    case 0x27: return DriveState::OperationEnabled;
    case 0x07: return DriveState::QuickStopActive;
    default: return DriveState::Unknown;
    }
}

QString stateName(DriveState state)
{
    switch (state) {
    case DriveState::NotReady: return QStringLiteral("Not Ready to Switch On");
    case DriveState::SwitchOnDisabled: return QStringLiteral("Switch On Disabled");
    case DriveState::ReadyToSwitchOn: return QStringLiteral("Ready to Switch On");
    case DriveState::SwitchedOn: return QStringLiteral("Switched On");
    case DriveState::OperationEnabled: return QStringLiteral("Operation Enabled");
    case DriveState::QuickStopActive: return QStringLiteral("Quick Stop Active");
    case DriveState::FaultReactionActive: return QStringLiteral("Fault Reaction Active");
    case DriveState::Fault: return QStringLiteral("Fault");
    case DriveState::Unknown: break;
    }
    return QStringLiteral("未知状态");
}

bool disabledState(DriveState state)
{
    return state == DriveState::SwitchOnDisabled || state == DriveState::Fault || state == DriveState::NotReady;
}

qint64 countsToMillidegrees(qint64 counts, int gear, int encoderResolution)
{
    return divideRounded(counts * 360000, qint64(encoderResolution) * gear);
}

qint64 millidegreesToCounts(qint64 millidegrees, int gear, int encoderResolution)
{
    return divideRounded(millidegrees * encoderResolution * gear, 360000);
}

qint64 rpmToMillidegreesPerSecond(qint64 rpm, int gear)
{
    return divideRounded(rpm * 6000, gear);
}

qint64 millidegreesPerSecondToMilliRpm(qint64 velocity, int gear)
{
    return gear > 0 ? divideRounded(velocity * gear, 6) : 0;
}

bool fitsInt32(qint64 value)
{
    return value >= -2147483648LL && value <= 2147483647LL;
}

QByteArray sdo(quint8 command, quint16 index, quint8 sub, quint32 value)
{
    QByteArray frame(8, '\0');
    frame[0] = char(command);
    frame[1] = char(index & 0xff);
    frame[2] = char(index >> 8);
    frame[3] = char(sub);
    for (int i = 0; i < 4; ++i) frame[4 + i] = char((value >> (8 * i)) & 0xff);
    return frame;
}

QString abortText(quint32 code)
{
    QString meaning;
    switch (code) {
    case 0x05030000U: meaning = QStringLiteral("分段翻转位错误"); break;
    case 0x05040000U: meaning = QStringLiteral("SDO 超时"); break;
    case 0x05040001U: meaning = QStringLiteral("命令字无效"); break;
    case 0x06010001U: meaning = QStringLiteral("只写"); break;
    case 0x06010002U: meaning = QStringLiteral("只读"); break;
    case 0x06020000U: meaning = QStringLiteral("对象不存在"); break;
    case 0x06070010U: meaning = QStringLiteral("长度不符"); break;
    case 0x06090011U: meaning = QStringLiteral("子索引不存在"); break;
    case 0x06090030U: meaning = QStringLiteral("数值超出范围"); break;
    case 0x08000022U: meaning = QStringLiteral("当前设备状态不允许"); break;
    default: meaning = QStringLiteral("中止"); break;
    }
    return QStringLiteral("0x%1 %2").arg(code, 8, 16, QLatin1Char('0')).arg(meaning);
}
}
