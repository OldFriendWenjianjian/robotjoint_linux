#pragma once

#include "canframe.h"
#include "canopen.h"
#include "protocol.h"

#include <QByteArray>
#include <QList>
#include <QMap>
#include <cstdlib>
#include <functional>

// Simulated joint firmware following firmware/CANOPEN.md: NMT, heartbeat, EMCY,
// TPDO1-3, RPDO1-2, expedited SDO, the 0x2020 text domain and the CiA 402 state
// machine (model confirmation, calibration, control timeout, PP set-point
// handshake, halt, PV). No hardware is involved.
class FakeJoint {
public:
    using State = CanOpen::DriveState;

    std::function<void(const CanFrame &)> out;
    // Fault injection: return true to suppress one outgoing frame.
    std::function<bool(const CanFrame &)> drop;
    bool silent = false;        // nothing is transmitted (cable unplugged)
    QByteArray uid = "00320024463050172038394D"; // INFO UID
    QByteArray telemetryExtra;  // appended to TELEM, e.g. " CANTEC=0 CANREC=0 CANBO=0 CANLOST=0"
    bool ignoreDisable = false; // controlword Disable Voltage has no effect; NMT Stop still does
    bool refuseShutdown = false;
    bool faultPersists = false; // Fault Reset is refused (the cause is still present)
    bool resetRestarts = false; // Fault Reset restarts the MCU, like the firmware with FLT != 0

    // Swing arm (firmware/ARM.md): text commands over 0x2020, accepted in Switch On Disabled only.
    // Motion started there ends on STOP, NMT Stop / Pre-operational, or 1.5 s without any SDO request.
    bool arm = false;           // CAPS ARM and the TELEM ARM fields
    bool refuseArmStop = false; // the text STOP is answered with an error
    bool armCalibrated = true;
    int armState = 0;           // ARMST
    bool armSwinging = false;   // ARMSWING: ARMSW 1 while ARMST is 2
    qint32 armTarget = 0;
    int armWatchdogStops = 0;
    qint64 armBrakeUntil = 0;   // ARMBR 1: STOP lowers the arm under a damping brake until then
    QList<qint64> keepalives;   // times of expedited reads of 0x2021
    // Encoder-free speed (IFSPEED): local motion over 0x2020 like the arm, same watchdog and STOP.
    bool ifSpeed = false;
    int ifSpeedWatchdogStops = 0;
    qint64 lastSdo = 0;

    quint8 node = 7;
    quint32 product = CanOpen::ProductCode, version = 0x00030000U;
    quint16 heartbeatMs = 250, controlTimeoutMs = 300;
    int calibrationMs = 0, consoleDelayMs = 2;
    bool confirmed = true, calibrated = false;
    int model = 2;

    qint64 now = 0;
    quint8 nmt = CanOpen::Nmt::PreOperationalState;
    State state = State::SwitchOnDisabled;
    quint16 controlword = 0, errorCode = 0;
    quint32 faults = 0;
    qint8 mode = CanOpen::Mode::ProfilePosition, modeDisplay = CanOpen::Mode::ProfilePosition;
    qint64 micro = 0; // position in 0.000001 degree
    qint32 velocity = 0, targetObject = 0, activeTarget = 0, targetVelocity = 0;
    bool setpointAck = false, halt = false, calibrating = false;
    qint64 calibrationEnd = 0, lastControl = 0;

    QList<CanFrame> received;
    QList<quint16> controlwords;
    QList<QByteArray> console;
    QMap<QString, QString> parameters = JointProtocol::parseFields(
        "PARAMS API=1 TAPI=1 CAPI=1 NVAPI=1 SKP=2500 SKI=5000 PPK=40 SWIN=20 ICC=800 ICP=800 IPT=0 IRT=2000 "
        "IRATE=5000 IFRATE=5000 IUSED=0 NVCAL=0 NVE0=0 MTYPE=2 MCONF=1 GEAR=36 POLES=21 EDIR=-1 E0=0 "
        "Uoff=2075 Voff=2064 PERF=0 RMAX=2500 PVEL=200 VLIM=1000 SMOD=80 PLIM=0 PMIN=-1000000000 "
        "PMAX=1000000000 CANID=7 NODE=1 BAUD=115200 CAL=0 ENCRES=16384 CFGAPI=1 NVPARAM=1 NVSEQ=7 "
        "NVMOTOR=2 CFGDIRTY=0");

    qint32 position() const { return qint32(micro / 1000); }

    void start()
    {
        send(CanOpen::Cob::Heartbeat + node, QByteArray(1, '\0'));
        m_heartbeat = now;
    }

    void reboot()
    {
        m_rebootAt = 0;
        m_lastSegment.clear();
        nmt = CanOpen::Nmt::PreOperationalState;
        state = State::SwitchOnDisabled;
        confirmed = calibrated = calibrating = setpointAck = halt = false;
        armState = 0;
        armBrakeUntil = 0;
        controlword = 0;
        velocity = targetVelocity = 0;
        m_transfer = 0;
        m_pending = false;
        m_reply.clear();
        start();
    }

    void fault(quint16 code, quint32 bits)
    {
        state = State::Fault;
        faults |= bits;
        errorCode = code;
        calibrating = setpointAck = false;
        velocity = 0;
        QByteArray emcy(8, '\0');
        put16(emcy, 0, code);
        emcy[2] = char(1);
        put32(emcy, 3, faults);
        send(CanOpen::Cob::Emergency + node, emcy);
    }

    quint16 statusword() const
    {
        quint16 word = 0;
        switch (state) {
        case State::SwitchOnDisabled: word = 0x40; break;
        case State::ReadyToSwitchOn: word = 0x21; break;
        case State::SwitchedOn: word = 0x23; break;
        case State::OperationEnabled: word = 0x27; break;
        case State::QuickStopActive: word = 0x07; break;
        case State::FaultReactionActive: word = 0x0F; break;
        case State::Fault: word = 0x08; break;
        case State::NotReady:
        case State::Unknown: word = 0; break;
        }
        word |= CanOpen::Status::VoltageEnabled | CanOpen::Status::Remote;
        if (confirmed) word |= CanOpen::Status::ModelConfirmed;
        if (calibrating) word |= CanOpen::Status::Calibrating;
        if (state == State::OperationEnabled && modeDisplay == CanOpen::Mode::ProfilePosition) {
            if (setpointAck) word |= CanOpen::Status::SetpointAcknowledge;
            if (position() == activeTarget) word |= CanOpen::Status::TargetReached;
        }
        return word;
    }

    void advance(qint64 time)
    {
        const qint64 dt = time - now;
        if (dt <= 0) return;
        now = time;
        if (m_rebootAt) {
            if (now >= m_rebootAt) {
                faults = 0;
                errorCode = 0;
                reboot();
            }
            return;
        }
        if (calibrating && now >= calibrationEnd) enterOperation();
        if (state == State::OperationEnabled && now - lastControl > controlTimeoutMs) fault(0x8130, 1U << 10);
        if (armMoving() && now - lastSdo > 1500) {
            armState = 0;
            ++armWatchdogStops;
        }
        if (ifSpeed && now - lastSdo > 1500) {
            ifSpeed = false;
            ++ifSpeedWatchdogStops;
        }
        velocity = 0;
        if (state == State::OperationEnabled && modeDisplay == CanOpen::Mode::ProfileVelocity) {
            velocity = (controlword & CanOpen::Control::Halt) ? 0 : targetVelocity;
            micro += qint64(velocity) * dt;
        } else if (state == State::OperationEnabled && !halt && position() != activeTarget) {
            const qint64 step = 100000 * dt; // 100 degree/s
            const qint64 goal = qint64(activeTarget) * 1000;
            velocity = goal > micro ? 100000 : -100000;
            micro = goal > micro ? qMin(goal, micro + step) : qMax(goal, micro - step);
        }
        if (m_pending && now >= m_replyAt) respond();
        if (heartbeatMs && now - m_heartbeat >= heartbeatMs) {
            m_heartbeat = now;
            send(CanOpen::Cob::Heartbeat + node, QByteArray(1, char(nmt)));
        }
        if (nmt != CanOpen::Nmt::Operational) return;
        if (now - m_tpdo >= 10) {
            m_tpdo = now;
            QByteArray tpdo1(7, '\0');
            put16(tpdo1, 0, statusword());
            tpdo1[2] = char(modeDisplay);
            put32(tpdo1, 3, quint32(position()));
            send(CanOpen::Cob::Tpdo1 + node, tpdo1);
            QByteArray tpdo2(8, '\0');
            put32(tpdo2, 0, quint32(velocity));
            put16(tpdo2, 4, quint16(qint16(velocity ? 321 : 0)));
            put16(tpdo2, 6, 24000);
            send(CanOpen::Cob::Tpdo2 + node, tpdo2);
        }
        if (now - m_tpdo3 >= 100) {
            m_tpdo3 = now;
            QByteArray tpdo3(8, '\0');
            put16(tpdo3, 0, errorCode);
            put32(tpdo3, 2, faults);
            put16(tpdo3, 6, 315);
            send(CanOpen::Cob::Tpdo3 + node, tpdo3);
        }
    }

    void receive(const CanFrame &frame)
    {
        received.append(frame);
        const auto &d = frame.data;
        if (frame.extended || m_rebootAt) return;
        if (frame.id == CanOpen::Cob::Nmt) {
            if (d.size() != 2 || (quint8(d[1]) != node && d[1])) return;
            const quint8 command = quint8(d[0]);
            if (command == CanOpen::Nmt::Start) nmt = CanOpen::Nmt::Operational;
            else if (command == CanOpen::Nmt::Stop || command == CanOpen::Nmt::PreOperational) {
                nmt = command == CanOpen::Nmt::Stop ? CanOpen::Nmt::Stopped : CanOpen::Nmt::PreOperationalState;
                if (state == State::SwitchedOn || state == State::OperationEnabled) disable();
                if (armMoving()) armState = 0;
            } else if (command == CanOpen::Nmt::ResetNode) reboot();
            return;
        }
        if (frame.id == CanOpen::Cob::SdoRequest + node) {
            if (d.size() == 8 && nmt != CanOpen::Nmt::Stopped) {
                lastSdo = now;
                sdo(d);
            }
            return;
        }
        if (nmt != CanOpen::Nmt::Operational) return;
        if (frame.id == CanOpen::Cob::Rpdo1 + node && d.size() == 7) {
            setMode(qint8(d[2]));
            targetObject = qint32(le32(d, 3));
            control(le16(d, 0));
        } else if (frame.id == CanOpen::Cob::Rpdo2 + node && d.size() == 6) {
            const qint32 value = qint32(le32(d, 2));
            if (std::abs(value) <= maxVelocity()) targetVelocity = value;
            control(le16(d, 0));
        }
    }

private:
    qint64 m_heartbeat = 0, m_tpdo = -1000, m_tpdo3 = -1000, m_replyAt = 0, m_rebootAt = 0;
    int m_transfer = 0, m_length = 0, m_offset = 0;
    quint8 m_toggle = 0;
    bool m_pending = false;
    quint16 m_requestSequence = 0;
    QByteArray m_request, m_rx, m_reply, m_lastSegment, m_lastSegmentReply;

    static quint16 le16(const QByteArray &d, int at) { return quint16(quint8(d[at]) | (quint8(d[at + 1]) << 8)); }
    static quint32 le32(const QByteArray &d, int at) { return quint32(le16(d, at)) | (quint32(le16(d, at + 2)) << 16); }
    static void put16(QByteArray &d, int at, quint16 v) { d[at] = char(v & 0xff); d[at + 1] = char(v >> 8); }
    static void put32(QByteArray &d, int at, quint32 v) { put16(d, at, quint16(v & 0xffff)); put16(d, at + 2, quint16(v >> 16)); }
    qint32 maxVelocity() const { return qint32(CanOpen::rpmToMillidegreesPerSecond(2500, 36)); }
    bool armMoving() const { return armState >= 1 && armState <= 3; }

    void send(quint32 id, const QByteArray &data)
    {
        if (silent || !out) return;
        CanFrame frame;
        frame.id = id;
        frame.data = data;
        if (drop && drop(frame)) return;
        out(frame);
    }

    void disable()
    {
        state = State::SwitchOnDisabled;
        calibrating = setpointAck = false;
        velocity = 0;
    }

    void enterOperation()
    {
        calibrating = false;
        calibrated = true;
        state = State::OperationEnabled;
        modeDisplay = mode;
        activeTarget = position(); // PP holds the current position
        targetVelocity = 0;        // PV starts from zero speed
        setpointAck = false;
    }

    void setMode(qint8 value)
    {
        if (value == mode && value == modeDisplay) return;
        mode = value;
        if (state == State::OperationEnabled && modeDisplay != value) {
            activeTarget = position();
            targetVelocity = 0;
            setpointAck = false;
        }
        modeDisplay = value;
    }

    quint32 control(quint16 word)
    {
        controlwords.append(word);
        const quint16 previous = controlword;
        controlword = word;
        lastControl = now;
        if (state == State::Fault || state == State::FaultReactionActive) {
            if ((word & 0x80) && !(previous & 0x80)) {
                if (faultPersists) return CanOpen::Abort::State;
                state = State::SwitchOnDisabled;
                send(CanOpen::Cob::Emergency + node, QByteArray(8, '\0'));
                if (resetRestarts) m_rebootAt = now + 30;
                else {
                    faults = 0;
                    errorCode = 0;
                }
            }
            return 0;
        }
        if (!(word & 0x02)) {
            if (!ignoreDisable) disable();
            return 0;
        }
        if (!(word & 0x04)) {
            if (state == State::OperationEnabled) disable();
            return 0;
        }
        if ((word & 0x87) == 0x06) {
            if (state == State::SwitchOnDisabled) {
                if (!confirmed || refuseShutdown) return CanOpen::Abort::State;
                state = State::ReadyToSwitchOn;
            } else if (state == State::SwitchedOn || state == State::OperationEnabled) {
                state = State::ReadyToSwitchOn;
                calibrating = false;
            }
        } else if ((word & 0x8F) == 0x07) {
            if (state == State::ReadyToSwitchOn || state == State::OperationEnabled) state = State::SwitchedOn;
        } else if ((word & 0x8F) == 0x0F) {
            if (state == State::SwitchedOn && !calibrating) {
                if (calibrated || !calibrationMs) enterOperation();
                else {
                    calibrating = true;
                    calibrationEnd = now + calibrationMs;
                }
            }
        }
        if (state == State::OperationEnabled && modeDisplay == CanOpen::Mode::ProfilePosition) {
            if ((word & 0x10) && !(previous & 0x10)) {
                activeTarget = targetObject;
                setpointAck = true;
            }
            if (!(word & 0x10)) setpointAck = false;
            halt = word & CanOpen::Control::Halt;
        }
        return 0;
    }

    void answer(quint8 command, quint16 index, quint8 sub, quint32 value)
    {
        send(CanOpen::Cob::SdoResponse + node, CanOpen::sdo(command, index, sub, value));
    }
    void abort(quint16 index, quint8 sub, quint32 code)
    {
        m_transfer = 0;
        answer(0x80, index, sub, code);
    }

    bool readObject(quint16 index, quint8 sub, quint32 *value, int *size) const
    {
        const quint32 key = (quint32(index) << 8) | sub;
        switch (key) {
        case 0x100000: *value = 0x00020192; *size = 4; return true;
        case 0x101700: *value = heartbeatMs; *size = 2; return true;
        case 0x101802: *value = product; *size = 4; return true;
        case 0x101803: *value = version; *size = 4; return true;
        case 0x101804: *value = 0x0123abcd; *size = 4; return true;
        case 0x200100: *value = quint32(model); *size = 1; return true;
        case 0x200300: *value = controlTimeoutMs; *size = 2; return true;
        case 0x202100: *value = 1; *size = 1; return true;
        case 0x604000: *value = controlword; *size = 2; return true;
        case 0x604100: *value = statusword(); *size = 2; return true;
        case 0x606000: *value = quint8(mode); *size = 1; return true;
        case 0x606100: *value = quint8(modeDisplay); *size = 1; return true;
        case 0x606400: *value = quint32(position()); *size = 4; return true;
        case 0x606C00: *value = quint32(velocity); *size = 4; return true;
        case 0x607A00: *value = quint32(targetObject); *size = 4; return true;
        case 0x60FF00: *value = quint32(targetVelocity); *size = 4; return true;
        default: return false;
        }
    }

    quint32 writeObject(quint16 index, quint8 sub, quint32 value, int size)
    {
        quint32 old = 0;
        int wanted = 0;
        if (!readObject(index, sub, &old, &wanted)) return 0x06020000U;
        if (size != wanted) return CanOpen::Abort::Length;
        switch (index) {
        case 0x6040: return control(quint16(value));
        case 0x6060:
            if (value != 1 && value != 3) return CanOpen::Abort::Range;
            setMode(qint8(value));
            return 0;
        case 0x607A: targetObject = qint32(value); return 0;
        case 0x60FF:
            if (std::abs(qint32(value)) > maxVelocity()) return CanOpen::Abort::Range;
            targetVelocity = qint32(value);
            return 0;
        case 0x2001:
            if (state != State::SwitchOnDisabled) return CanOpen::Abort::State;
            if (value < 1 || value > 4) return CanOpen::Abort::Range;
            model = int(value);
            confirmed = true;
            return 0;
        case 0x1017: heartbeatMs = quint16(value); return 0;
        case 0x2003: controlTimeoutMs = quint16(value); return 0;
        default: return 0x06010002U;
        }
    }

    void sdo(const QByteArray &p)
    {
        const quint8 command = quint8(p[0]);
        const quint16 index = le16(p, 1);
        const quint8 sub = quint8(p[3]);
        if (command == 0x80) {
            m_transfer = 0;
            m_lastSegment.clear();
            return;
        }
        if ((command & 0xE0) == 0x00 || (command & 0xE0) == 0x60) {
            // A repeated segment request: the answer was lost, repeat it without executing again.
            if (!m_lastSegment.isEmpty() && p == m_lastSegment) {
                send(CanOpen::Cob::SdoResponse + node, m_lastSegmentReply);
                return;
            }
            m_lastSegment = p;
        } else {
            m_lastSegment.clear();
        }
        if (m_transfer == 1 && (command & 0xE0) == 0x00) {
            if ((command & 0x10) != m_toggle) { abort(0x2020, 0, CanOpen::Abort::Toggle); return; }
            const int count = 7 - ((command >> 1) & 7);
            if ((!(command & 1) && count != 7) || m_rx.size() + count > m_length) { abort(0x2020, 0, CanOpen::Abort::Length); return; }
            m_rx += p.mid(1, count);
            m_lastSegmentReply = CanOpen::sdo(quint8(0x20 | m_toggle), 0, 0, 0);
            send(CanOpen::Cob::SdoResponse + node, m_lastSegmentReply);
            m_toggle ^= 0x10;
            if (command & 1) {
                m_transfer = 0;
                JointProtocol::Decoder decoder;
                const auto frames = decoder.feed(m_rx);
                if (m_rx.size() != m_length || frames.size() != 1 || frames[0].type != 1 || frames[0].node != node) return;
                m_request = frames[0].payload;
                m_requestSequence = frames[0].sequence;
                console.append(m_request);
                m_pending = true;
                m_replyAt = now + consoleDelayMs;
            }
            return;
        }
        if (m_transfer == 2 && (command & 0xE0) == 0x60) {
            if ((command & 0x10) != m_toggle) { abort(0x2020, 0, CanOpen::Abort::Toggle); return; }
            const int remaining = int(m_reply.size()) - m_offset;
            const int count = qMin(7, remaining);
            QByteArray segment(8, '\0');
            segment[0] = char(m_toggle | ((7 - count) << 1) | (remaining <= 7 ? 1 : 0));
            for (int i = 0; i < count; ++i) segment[1 + i] = m_reply[m_offset + i];
            m_offset += count;
            m_toggle ^= 0x10;
            if (remaining <= 7) m_transfer = 0;
            m_lastSegmentReply = segment;
            send(CanOpen::Cob::SdoResponse + node, segment);
            return;
        }
        if (index == 0x2020 && sub == 0) {
            if (command == 0x21) {
                const quint32 size = le32(p, 4);
                if (size < 11 || size > 73) { abort(index, sub, CanOpen::Abort::Length); return; }
                if (m_pending) { abort(index, sub, CanOpen::Abort::State); return; }
                m_transfer = 1;
                m_length = int(size);
                m_rx.clear();
                m_reply.clear();
                m_toggle = 0;
                answer(0x60, index, sub, 0);
            } else if (command == 0x40) {
                if (m_pending || m_reply.isEmpty()) { abort(index, sub, CanOpen::Abort::State); return; }
                m_transfer = 2;
                m_offset = 0;
                m_toggle = 0;
                answer(0x41, index, sub, quint32(m_reply.size()));
            } else abort(index, sub, CanOpen::Abort::Command);
            return;
        }
        if (command == 0x40) {
            quint32 value = 0;
            int size = 0;
            if (!readObject(index, sub, &value, &size)) { abort(index, sub, 0x06020000U); return; }
            if (index == 0x2021) keepalives.append(now);
            answer(quint8(0x43 | ((4 - size) << 2)), index, sub, value);
            return;
        }
        if ((command & 0xE2) == 0x22) {
            const int size = (command & 1) ? 4 - ((command >> 2) & 3) : 4;
            quint32 value = le32(p, 4);
            if (size < 4) value &= (1U << (8 * size)) - 1U;
            if (const quint32 error = writeObject(index, sub, value, size)) abort(index, sub, error);
            else answer(0x60, index, sub, 0);
            return;
        }
        abort(index, sub, CanOpen::Abort::Command);
    }

    QByteArray telemetry() const
    {
        const bool running = state == State::OperationEnabled || armMoving() || ifSpeed;
        const char *st = running ? "RUN" : calibrating ? "ALIGN" : state == State::Fault ? "FAULT" : "WAIT";
        const char *motion = ifSpeed ? "IFSPEED" : armMoving() ? "ARM" : !running ? "OFF"
            : modeDisplay == CanOpen::Mode::ProfileVelocity ? "SPEED" : "POSITION";
        const bool owned = state == State::ReadyToSwitchOn || state == State::SwitchedOn || state == State::OperationEnabled;
        const auto counts = CanOpen::millidegreesToCounts(position(), 36);
        QByteArray text = "TELEM API=1 MS=" + QByteArray::number(now) + " ST=" + st + " MODE=" + motion
            + " EN=" + (running ? "1" : "0") + " MOE=" + (running ? "1" : "0") + " START=0 FLT=" + QByteArray::number(faults)
            + " ANG=123 ENC=1 SPDm=" + QByteArray::number(CanOpen::millidegreesPerSecondToMilliRpm(velocity, 36))
            + " SPDV=1 POS=" + QByteArray::number(counts) + " POSAPI=1 POSVALID=1 NVPOS=1 PTGT=" + QByteArray::number(counts)
            + " IQ=0 BUSmV=24000 MOSmC=30000 MOSOK=1 MTYPE=" + QByteArray::number(model) + " MCONF=" + (confirmed ? "1" : "0")
            + " GEAR=36 RMAX=2500 CANOWN=" + (owned ? "1" : "0") + " PLIM=" + parameters.value("PLIM").toLatin1() + " READY=1" + telemetryExtra;
        if (arm)
            text += " ARMST=" + QByteArray::number(armState) + " ARMCALP=0 ARMOK=" + (armCalibrated ? "1" : "0")
                + " ARMANG=0 ARMTGT=" + QByteArray::number(armTarget) + " ARMVEL=0 ARMERR=0 ARMSETMS=0 ARMN=0 ARMFAIL=0"
                + " ARMBR=" + (armMoving() ? "2" : armBrakeUntil > now ? "1" : "0")
                + " ARMSW=" + (armSwinging && armState == 2 ? "1" : "0");
        return text;
    }

    QByteArray armCommand(const QList<QByteArray> &words)
    {
        const auto &verb = words.first();
        if (verb == "STOP") {
            if (refuseArmStop) return "ERR BUSY";
            if (armMoving()) armBrakeUntil = now + 600;
            armState = 0;
            armSwinging = false;
            ifSpeed = false;
            disable();
            return armBrakeUntil > now ? "OK STOP ARM BRAKE" : "OK STOP PWM OFF";
        }
        if (verb == "ARMLOAD" && words.size() == 3) {
            if (armMoving() || state != State::SwitchOnDisabled) return "ERR ARMLOAD REQUIRES STOPPED";
            parameters["ARMLOADG"] = QString::fromLatin1(words[1]);
            parameters["ARMLOADMM"] = QString::fromLatin1(words[2]);
            return "OK ARMLOAD G=" + words[1] + " MM=" + words[2];
        }
        // Motion over 0x2020 only while CiA 402 does not own the drive (local motion).
        if (state != State::SwitchOnDisabled) return "ERR CAN OWNS CONTROL";
        if (verb == "ARMCAL" && words.size() == 1) {
            armState = 1;
            armSwinging = false;
            return "OK ARMCAL STARTED";
        }
        if (verb == "ARM" && words.size() == 2) {
            if (!armCalibrated) return "ERR ARM NOT CALIBRATED";
            armState = 2;
            armSwinging = false;
            armTarget = words[1].toInt();
            return "OK ARM TARGET=" + words[1];
        }
        if (verb == "ARMSWING" && words.size() == 3) {
            if (!armCalibrated) return "ERR ARM NOT CALIBRATED";
            armState = 2;
            armSwinging = true;
            armTarget = words[1].toInt();
            return "OK ARMSWING A=" + words[1] + " B=" + words[2];
        }
        if (verb == "ARMHOLD" && words.size() == 1) {
            armState = 3;
            armSwinging = false;
            return "OK ARMHOLD ANG=0";
        }
        return "ERR COMMAND; SEND HELP";
    }

    void respond()
    {
        m_pending = false;
        const auto words = m_request.toUpper().simplified().split(' ');
        const auto verb = words.first();
        QByteArray text;
        if (verb == "INFO") {
            text = "INFO API=1 FWVER=196608 RS485API=1 CANAPI=1 NODE=1 CANID=" + QByteArray::number(node)
                + " UID=" + uid + " ENCRES=16384 HW=STM32G473 "
                  "CAPS=TELEM,PARAMS,SPEED,IFSPEED,POSITION,CURRENTCFG,TUNE,CALSTORE,PARAMSTORE,PROFILE" + (arm ? ",ARM" : "");
        } else if (verb == "PARAMS") {
            auto fields = parameters;
            fields["MCONF"] = confirmed ? "1" : "0";
            fields["MTYPE"] = QString::number(model);
            text = "PARAMS";
            for (auto i = fields.cbegin(); i != fields.cend(); ++i) text += ' ' + i.key().toLatin1() + '=' + i.value().toLatin1();
        } else if (verb == "TELEM") {
            text = telemetry();
        } else if (verb == "SPEED" || verb == "POSITION" || verb == "MOVE" || verb == "HOLD" || verb == "START") {
            text = "ERR USE CIA402";
        } else if (verb == "PVEL" && words.size() == 2) {
            parameters["PVEL"] = QString::fromLatin1(words[1]);
            text = "OK PVEL";
        } else if (verb == "PARAMSAVE") {
            text = "OK PARAMSAVE";
        } else if (verb == "ZEROPOS") {
            if (state != State::SwitchOnDisabled) text = "ERR ZEROPOS REQUIRES STOPPED LIMIT OFF";
            else {
                micro = 0;
                text = "OK ZEROPOS";
            }
        } else if (verb == "IFSPEED" && words.size() == 2) {
            if (state != State::SwitchOnDisabled) text = "ERR CAN OWNS CONTROL";
            else if (words[1] == "0" && !ifSpeed) text = "OK IFSPEED PRESET RPM=0; PWM OFF";
            else {
                ifSpeed = true;
                text = "OK IFSPEED RPM=" + words[1];
            }
        } else if (verb == "STOP" && ifSpeed && !arm) {
            ifSpeed = false;
            disable();
            text = "OK STOP PWM OFF";
        } else if (arm && (verb == "STOP" || verb.startsWith("ARM"))) {
            text = armCommand(words);
        } else {
            text = "ERR COMMAND; SEND HELP";
        }
        m_reply = JointProtocol::encode(node, 2, m_requestSequence, text + "\r\n");
    }
};
