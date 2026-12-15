#pragma once
#include <QByteArray>
#include <QMap>
#include <QMetaType>
#include <QString>
#include <QVector>

namespace JointProtocol {
constexpr int MaxPayload = 4096;
constexpr int MaxCommand = 63;
struct Frame { quint8 node; quint8 type; quint16 sequence; QByteArray payload; };
quint16 crc16(const QByteArray &data);
QByteArray encode(quint8 node, quint8 type, quint16 sequence, const QByteArray &payload);
class Decoder {
public:
    QVector<Frame> feed(const QByteArray &bytes);
    void clear();
    quint64 errors() const { return m_errors; }
private:
    QByteArray m_buffer;
    quint64 m_errors = 0;
};
using Fields = QMap<QString, QString>;
Fields parseFields(const QByteArray &line);
bool integer(const Fields &fields, const QString &key, qint64 *value);
bool validInfo(const Fields &fields);
bool validTelemetry(const Fields &fields);
bool validParameters(const Fields &fields);
QString faultText(quint32 mask);
bool hasCapability(const Fields &info, const QString &capability);

// Swing-arm mode, firmware/ARM.md.
namespace Arm {
enum State { Off = 0, Calibrating = 1, Moving = 2, Holding = 3, CalibrationFailed = 4, Backlash = 5 };
enum Bridge { BridgeOff = 0, Braking = 1, Running = 2 }; // ARMBR; Braking: damped descent after STOP
constexpr qint64 TargetLimit = 360000;      // 0.001 degree, output shaft
constexpr qint64 LoadGramsLimit = 20000;
constexpr qint64 LoadMillimetersLimit = 1000;
constexpr qint64 SpeedMinimum = 10, SpeedLimit = 360;              // degree/s (firmware ARM_VMAX_LIMIT)
constexpr qint64 AccelerationMinimum = 100, AccelerationLimit = 20000; // degree/s^2
constexpr qint64 CurrentMinimum = 1000, CurrentLimit = 40000;      // mA (firmware ARM_CUR_LIMIT_MA)
constexpr qint64 DumpLimit = 2000;                                 // W (firmware ARM_DUMP_LIMIT_W)
}
struct ArmTelemetry {
    int state = Arm::Off, progress = 0, failure = 0;
    int bridge = -1; // ARMBR, -1 when the firmware does not report it
    bool calibrated = false, swinging = false; // swinging: ARMSW=1 (ARMSWING)
    qint64 angle = 0, target = 0, velocity = 0, error = 0, settleMs = 0, moves = 0;
    // ARMBL (gear backlash, output shaft): -1 none or firmware without it; ARMBLF failure code.
    qint64 backlash = -1, backlashSpread = -1;
    int backlashStrokes = 0, backlashFailure = 0;
};
// False when the TELEM ARM fields are missing (older firmware) or invalid.
bool armTelemetry(const Fields &telemetry, ArmTelemetry *arm = nullptr);
// The arm controller runs (ARMBR 2, including a failed calibration waiting at the bottom;
// ARMST 1..3 and 5 on firmware without ARMBR; ARMSW 1). ARMLOAD is refused meanwhile and CAN keeps it alive.
bool armActive(const Fields &telemetry);
// mA, phase peak: the most current motor type 1..4 may use (firmware IMAX): 100 series 40 A, 86 series 21 A.
constexpr qint64 motorCurrentLimit(qint64 type) { return type == 1 || type == 2 ? 40000 : 21000; }
// Arm motion or encoder-free speed (MODE=IFSPEED): motion started over the text channel.
bool localMotionActive(const Fields &telemetry);
// ARMFAIL reason; empty for 0 and unknown codes.
QString armFailureText(int code);
// ARMBLF reason; empty for 0 and unknown codes.
QString armBacklashFailureText(int code);
// Each returns an empty command when a value is outside the ARM.md range.
QByteArray armLoadCommand(qint64 grams, qint64 millimeters);
QByteArray armMoveCommand(qint64 millidegrees);
QByteArray armSwingCommand(qint64 a, qint64 b); // millidegrees, back and forth a, b, a, ... until stopped
QByteArray armConfigCommand(qint64 speed, qint64 acceleration, qint64 deceleration, qint64 current, qint64 down = 0, qint64 dump = -1);
}
Q_DECLARE_METATYPE(JointProtocol::Fields)
