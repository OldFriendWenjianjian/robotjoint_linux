#pragma once

#include <QByteArray>
#include <QString>
#include <QtGlobal>

// Objects, units and state machine of firmware/CANOPEN.md (CiA 301 / CiA 402).
namespace CanOpen {
constexpr quint32 ProductCode = 0x47320001U;
constexpr quint32 MinimumVersion = 0x00030000U;
constexpr int EncoderResolution = 16384;

namespace Cob {
constexpr quint32 Nmt = 0x000, Emergency = 0x080, Tpdo1 = 0x180, Rpdo1 = 0x200, Tpdo2 = 0x280,
                  Rpdo2 = 0x300, Tpdo3 = 0x380, SdoResponse = 0x580, SdoRequest = 0x600, Heartbeat = 0x700;
}
namespace Nmt {
constexpr quint8 Start = 1, Stop = 2, PreOperational = 128, ResetNode = 129, ResetCommunication = 130;
constexpr quint8 BootUp = 0, Stopped = 4, Operational = 5, PreOperationalState = 127;
}
namespace Status {
constexpr quint16 VoltageEnabled = 0x0010, Warning = 0x0080, Remote = 0x0200, TargetReached = 0x0400,
                  InternalLimit = 0x0800, SetpointAcknowledge = 0x1000, ModelConfirmed = 0x4000,
                  Calibrating = 0x8000;
}
namespace Control {
constexpr quint16 DisableVoltage = 0x0000, Shutdown = 0x0006, SwitchOn = 0x0007, EnableOperation = 0x000F,
                  NewSetpoint = 0x0010, ChangeImmediately = 0x0020, FaultReset = 0x0080, Halt = 0x0100;
}
namespace Mode {
constexpr qint8 ProfilePosition = 1, ProfileVelocity = 3;
}
namespace Abort {
constexpr quint32 Toggle = 0x05030000U, Timeout = 0x05040000U, Command = 0x05040001U, Length = 0x06070010U,
                  Range = 0x06090030U, State = 0x08000022U, General = 0x08000000U;
}

enum class DriveState {
    NotReady, SwitchOnDisabled, ReadyToSwitchOn, SwitchedOn, OperationEnabled,
    QuickStopActive, FaultReactionActive, Fault, Unknown
};
DriveState driveState(quint16 statusword);
QString stateName(DriveState state);
// PWM is off and the drive needs Shutdown or Fault Reset before it can move.
bool disabledState(DriveState state);

// TELEM / RS485 units: motor encoder counts and 0.001 motor rpm.
// PDO units: 0.001 degree and 0.001 degree/s at the output shaft.
// All conversions round half away from zero; gear must be positive.
qint64 countsToMillidegrees(qint64 counts, int gear, int encoderResolution = EncoderResolution);
qint64 millidegreesToCounts(qint64 millidegrees, int gear, int encoderResolution = EncoderResolution);
qint64 rpmToMillidegreesPerSecond(qint64 rpm, int gear);
qint64 millidegreesPerSecondToMilliRpm(qint64 velocity, int gear);
bool fitsInt32(qint64 value);

// Expedited and segmented SDO request bytes (always 8 bytes).
QByteArray sdo(quint8 command, quint16 index = 0, quint8 sub = 0, quint32 value = 0);
QString abortText(quint32 code);
}
