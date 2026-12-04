#include "cansession.h"
#include "testwait.h"
extern "C" {
#include "joint_can.h"
#include "joint_rs485.h"
}

#include <QPointer>
#include <QSignalSpy>
#include <QtTest>
#include <cmath>
#include <cstring>
#include <functional>

namespace {
constexpr quint8 Node = 7;
constexpr double CountsPerMrpmMs = 16384.0 / 60000000.0;

// The firmware CANopen stack (joint_can.c) and frame codec (joint_rs485.c) run
// unchanged. Only the drive application behind joint_can_io_t is simulated,
// in motor-side units like the firmware's motor control. No hardware is opened.
class Board final : public QObject {
public:
    joint_can_t can{};
    joint_can_io_t io{};
    joint_rs485_t text{};
    QPointer<CanSession> host;
    QElapsedTimer clock;
    QTimer pump;
    std::function<bool(const CanFrame &)> dropToBoard, dropToHost;
    bool silent = false;

    bool confirmed = true, calibrated = true, calibrating = false, running = false, enabled = false;
    bool speedLoop = false, sawCalibrating = false;
    int calibrationMs = 0, motor = 2, pvel = 200, enableMode = JOINT_CAN_MODE_PP;
    qint64 calibrationEnd = 0, restartAt = -1, last = 0;
    double position = 0;
    qint32 target = 0, speedCommand = 0, speed = 0;
    quint32 faults = 0;
    int keepalives = 0, restarts = 0;
    QList<QPair<int, qint32>> actions;
    QList<QByteArray> console;
    QList<CanFrame> received;

    explicit Board(double counts = 0) : position(counts)
    {
        clock.start();
        io.context = this;
        io.send = [](void *context, const joint_can_frame_t *f) {
            auto *board = static_cast<Board *>(context);
            CanFrame frame;
            frame.id = f->id;
            frame.data = QByteArray(reinterpret_cast<const char *>(f->data), f->length);
            if (board->silent || (board->dropToHost && board->dropToHost(frame))) return true;
            // A USB adapter keeps FIFO order; queued delivery keeps it too.
            QTimer::singleShot(0, board, [board, frame] {
                if (board->host) board->host->receiveFrame(frame);
            });
            return true;
        };
        io.action = [](void *context, joint_can_action_t action, int32_t value, int32_t) {
            return static_cast<Board *>(context)->act(action, value);
        };
        io.text = [](void *context, const uint8_t *data, uint16_t size) {
            auto *board = static_cast<Board *>(context);
            if (board->text.ready || board->text.collecting) return false;
            board->text.rx_size = 0;
            board->text.tx_size = 0;
            for (uint16_t i = 0; i < size; ++i) joint_rs485_receive(&board->text, data[i], board->can.now);
            if (!board->text.ready) return false;
            QTimer::singleShot(2, board, [board] { board->respond(); });
            return true;
        };
        joint_rs485_init(&text, Node);
        joint_can_init(&can, &io, Node, 0);
        pump.setInterval(1);
        connect(&pump, &QTimer::timeout, this, [this] { step(); });
        pump.start();
    }

    void attach(CanSession &session)
    {
        host = &session;
        if (qEnvironmentVariableIsSet("JOINT_TEST_LOG")) {
            connect(&session, &CanSession::logMessage, this, [this](const QString &m) { qInfo().noquote() << clock.elapsed() << m; });
            connect(&session, &CanSession::linkError, this, [this](const QString &m) { qInfo().noquote() << clock.elapsed() << m; });
        }
        session.attachTransport([this](const CanFrame &frame) {
            received.append(frame);
            if (dropToBoard && dropToBoard(frame)) return true;
            joint_can_frame_t f{};
            f.id = frame.id;
            f.length = quint8(frame.data.size());
            f.extended = frame.extended;
            std::memcpy(f.data, frame.data.constData(), size_t(frame.data.size()));
            QTimer::singleShot(0, this, [this, f] {
                if (restartAt >= 0) return; // the MCU is restarting
                can.now = quint32(clock.elapsed());
                joint_can_receive(&can, &f);
            });
            return true;
        }, {}, Node);
    }

    qint64 counts() const { return qint64(std::llround(position)); }
    int count(int action) const
    {
        int n = 0;
        for (const auto &a : actions) n += a.first == action;
        return n;
    }
    qint32 lastValue(int action) const
    {
        for (auto i = actions.size() - 1; i >= 0; --i)
            if (actions.at(i).first == action) return actions.at(i).second;
        return INT32_MIN;
    }
    qsizetype find(quint32 id, const QByteArray &data, qsizetype from = 0) const
    {
        for (qsizetype i = from; i < received.size(); ++i)
            if (received.at(i).id == id && received.at(i).data == data) return i;
        return -1;
    }
    int sent(quint32 id, qsizetype from = 0) const
    {
        int n = 0;
        for (qsizetype i = from; i < received.size(); ++i) n += received.at(i).id == id;
        return n;
    }

private:
    void stopMotor()
    {
        running = enabled = calibrating = speedLoop = false;
        speedCommand = speed = 0;
    }
    void startLoop()
    {
        running = true;
        speedLoop = enableMode == JOINT_CAN_MODE_PV;
        speedCommand = 0;
        target = qint32(counts());
    }

    bool act(joint_can_action_t action, qint32 value)
    {
        actions.append({int(action), value});
        switch (action) {
        case JC_DISABLE: stopMotor(); return true;
        case JC_TIMEOUT: faults |= 1U << 10; stopMotor(); return true;
        case JC_ENABLE:
            if (faults || !confirmed) return false;
            enabled = true;
            enableMode = value;
            if (!calibrated && calibrationMs > 0) {
                calibrating = sawCalibrating = true;
                calibrationEnd = clock.elapsed() + calibrationMs;
            } else {
                startLoop();
            }
            return true;
        case JC_POSITION:
            if (!running) return false;
            speedLoop = false;
            target = value;
            return true;
        case JC_VELOCITY:
            if (!running) return false;
            speedLoop = true;
            speedCommand = value;
            return true;
        case JC_HOLD:
            if (!running) return false;
            speedLoop = false;
            target = qint32(counts());
            return true;
        case JC_HOME: position = 0; target = 0; return true;
        case JC_MOTOR:
            if (running || enabled) return false;
            motor = value;
            confirmed = true;
            return true;
        case JC_PROFILE_SPEED: pvel = value; return true;
        case JC_KEEPALIVE: ++keepalives; return true;
        case JC_FAULT_RESET:
            // The firmware answers the SDO, then restarts the MCU (main.c can_reset_mcu).
            stopMotor();
            restartAt = clock.elapsed() + 20;
            return true;
        case JC_NODE_RESET: return false;
        default: return true;
        }
    }

    void restart(qint64 now)
    {
        restartAt = -1;
        ++restarts;
        faults = 0;
        confirmed = false; // the model is confirmed again after every reset
        stopMotor();
        joint_rs485_init(&text, Node);
        joint_can_init(&can, &io, Node, quint32(now));
    }

    void step()
    {
        const qint64 now = clock.elapsed();
        const qint64 dt = now - last;
        last = now;
        if (restartAt >= 0) {
            if (now < restartAt) {
                can.now = quint32(now);
                joint_can_process(&can); // the firmware flushes its answers before the reset
                return;
            }
            restart(now);
        }
        if (calibrating && now >= calibrationEnd) {
            calibrating = false;
            calibrated = true;
            startLoop();
        }
        if (running && dt > 0) {
            if (speedLoop) {
                speed = speedCommand;
                position += speed * CountsPerMrpmMs * double(dt);
            } else {
                const double stepCounts = 2000000 * CountsPerMrpmMs * double(dt);
                const double delta = target - position;
                if (std::abs(delta) <= stepCounts) {
                    position = target;
                    speed = 0;
                } else {
                    position += delta > 0 ? stepCounts : -stepCounts;
                    speed = delta > 0 ? 2000000 : -2000000;
                }
            }
        } else if (!running) {
            speed = 0;
        }
        joint_can_feedback_t f{};
        f.position_counts = counts();
        f.position_target_counts = target;
        f.speed_mrpm = speed;
        f.target_speed_mrpm = speedCommand;
        f.iq_ma = speed ? 321 : 0;
        f.mos_mc = 31500;
        f.motor_mc = 30000;
        f.limit_min_counts = -1000000000;
        f.limit_max_counts = 1000000000;
        f.faults = faults;
        f.serial = 0x0123abcd;
        f.gear = 36;
        f.motor = quint16(motor);
        f.bus_mv = 24000;
        f.speed_limit_rpm = 2500;
        f.profile_speed_rpm = quint16(pvel);
        f.current_limit_ma = 800;
        f.confirmed = confirmed;
        f.ready = !faults;
        f.calibrating = calibrating;
        f.calibrated = calibrated;
        f.running = running;
        f.enabled = f.pwm = enabled;
        f.reached = running && !speedLoop && counts() == target;
        f.voltage = f.speed_valid = f.mos_valid = f.motor_valid = true;
        joint_can_feedback(&can, &f, quint32(now));
        joint_can_process(&can);
    }

    QByteArray telemetry() const
    {
        const char *state = running ? "RUN" : calibrating ? "ALIGN" : faults ? "FAULT" : "WAIT";
        const char *mode = !running ? "OFF" : speedLoop ? "SPEED" : "POSITION";
        return "TELEM API=1 MS=" + QByteArray::number(clock.elapsed()) + " ST=" + state + " MODE=" + mode
            + " EN=" + (enabled ? "1" : "0") + " MOE=" + (enabled ? "1" : "0") + " START=0 FLT=" + QByteArray::number(faults)
            + " ANG=123 ENC=1 SPDm=" + QByteArray::number(speed) + " SPDV=1 POS=" + QByteArray::number(counts())
            + " POSAPI=1 POSVALID=1 NVPOS=1 PTGT=" + QByteArray::number(target) + " IQ=0 BUSmV=24000 MOSmC=31500 MOSOK=1"
            + " MTYPE=" + QByteArray::number(motor) + " MCONF=" + (confirmed ? "1" : "0") + " GEAR=36 RMAX=2500 CANOWN="
            + (joint_can_owns_control(&can) ? "1" : "0") + " PLIM=0 READY=" + (faults ? "0" : "1");
    }

    QByteArray answer(const QByteArray &command)
    {
        const auto words = command.split(' ');
        const auto &verb = words.first();
        // joint_command_can_text_error(): motion goes through CiA 402 only.
        for (const char *motion : {"START", "SPEED", "POSITION", "MOVE", "HOLD"})
            if (verb == motion) return "ERR USE CIA402";
        if (verb == "CANID" || verb == "CANRESET") return "ERR NOT SUPPORTED OVER CAN";
        if (verb == "INFO")
            return "INFO API=1 FWVER=196608 RS485API=1 CANAPI=1 NODE=1 CANID=7 UID=00320024463050172038394D ENCRES=16384 "
                   "HW=STM32G473 CAPS=TELEM,PARAMS,SPEED,POSITION,CURRENTCFG,TUNE,CALSTORE,PARAMSTORE,PROFILE";
        if (verb == "TELEM") return telemetry();
        if (verb == "PARAMS")
            return "PARAMS API=1 TAPI=1 CAPI=1 NVAPI=1 SKP=2500 SKI=5000 PPK=40 SWIN=20 ICC=800 ICP=800 IPT=0 IRT=2000 "
                   "IRATE=5000 IFRATE=5000 IUSED=0 NVCAL=0 NVE0=0 MTYPE=" + QByteArray::number(motor) + " MCONF="
                + (confirmed ? "1" : "0") + " GEAR=36 POLES=21 EDIR=-1 E0=0 Uoff=2075 Voff=2064 PERF=0 RMAX=2500 PVEL="
                + QByteArray::number(pvel) + " VLIM=1000 SMOD=80 PLIM=0 PMIN=-1000000000 PMAX=1000000000 CANID=7 NODE=1 "
                  "BAUD=115200 CAL=0 ENCRES=16384 CFGAPI=1 NVPARAM=1 NVSEQ=7 NVMOTOR=2 CFGDIRTY=0";
        if (verb == "PVEL" && words.size() == 2) {
            pvel = words.at(1).toInt();
            return "OK PVEL";
        }
        if (verb == "ZEROPOS") {
            if (running || joint_can_owns_control(&can)) return "ERR ZEROPOS REQUIRES STOPPED LIMIT OFF";
            position = 0;
            target = 0;
            return "OK ZEROPOS";
        }
        if (verb == "PARAMSAVE") return "OK PARAMSAVE";
        return "ERR COMMAND; SEND HELP";
    }

    void respond()
    {
        char command[RS485_COMMAND_MAX + 1];
        if (!joint_rs485_command(&text, command)) return;
        console.append(QByteArray(command));
        const auto reply = answer(QByteArray(command)) + "\r\n";
        for (const char c : reply) joint_rs485_putc(&text, quint8(c));
        joint_rs485_finish(&text);
        joint_can_text_reply(&can, text.tx, text.tx_size);
        text.tx_size = 0;
    }
};

struct Bench {
    Board board;
    CanSession session;
    explicit Bench(const std::function<void(Board &)> &setup = {}, double counts = 0) : board(counts)
    {
        if (setup) setup(board);
        board.attach(session);
    }
    bool idle(int ms = 3000)
    {
        return waitUntil([this] { return session.fresh() && !session.busy(); }, ms);
    }
    bool command(const QByteArray &text, QSignalSpy &finished, int ms = 3000)
    {
        const auto before = finished.size();
        if (!idle(ms) || !session.requestCommand(text)) return false;
        return waitUntil([&] { return finished.size() > before; }, ms) && idle(ms);
    }
};

QByteArray reply(const QSignalSpy &finished) { return finished.last().at(2).toString().toLatin1(); }
bool succeeded(const QSignalSpy &finished) { return finished.last().at(1).toBool(); }
JointProtocol::Fields fields(const QSignalSpy &spy) { return spy.last().first().value<JointProtocol::Fields>(); }
}

class CanOpenEndToEndTests final : public QObject {
    Q_OBJECT
private slots:
    void apiVersion();
    void connectIsReadOnly();
    void speedRunsUnderKeepalive();
    void calibrationIsAwaited();
    void positionHoldAndModeChanges();
    void modelIsConfirmedBySdo();
    void textCommandsUseDomainObject();
    void controlTimeoutFaultThenReset();
    void stopFallsBackToNmtStop();
    void otherPortStopReleasesControl();
    void disconnectDisablesDrive();
    void lostSegmentAnswerIsRepeated();
    void silentNodeIsDetected();
};

void CanOpenEndToEndTests::apiVersion()
{
    QCOMPARE(JOINT_CAN_API_VERSION, 3U);
    QCOMPARE(quint32(JOINT_CAN_PRODUCT_CODE), CanOpen::ProductCode);
    QVERIFY(quint32(JOINT_CAN_SOFTWARE_VERSION) >= CanOpen::MinimumVersion);
    QCOMPARE(int(JOINT_CAN_TEXT_REQUEST_MAX), JointProtocol::MaxCommand + 10);
}

void CanOpenEndToEndTests::connectIsReadOnly()
{
    Bench bench({}, 12345);
    QSignalSpy info(&bench.session, &CanSession::infoReceived);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QVERIFY(bench.idle());
    QCOMPARE(info.size(), 1);
    QCOMPARE(bench.board.can.nmt, quint8(5));
    QCOMPARE(bench.board.console.mid(0, 3), (QList<QByteArray>{"INFO", "PARAMS", "TELEM"}));
    for (const auto &frame : bench.board.received) {
        QVERIFY(!frame.extended && frame.data.size() <= 8);
        QVERIFY(frame.id == 0 || frame.id == 0x607);
    }
    QCOMPARE(bench.board.count(JC_ENABLE), 0);
    QCOMPARE(joint_can_state(&bench.board.can), JC_SWITCH_ON_DISABLED);
    waitUntil([&] { return telemetry.size() >= 3; }, 1000);
    const auto sample = fields(telemetry);
    QVERIFY(JointProtocol::validTelemetry(sample));
    // TPDO1 carries 0.001 deg at the output shaft: 12345 counts = 7534.67 mdeg, sent as 7534.
    QVERIFY2(std::abs(sample.value("POS").toLongLong() - 12345) <= 2, qPrintable(sample.value("POS")));
    QCOMPARE(sample.value("MOSmC"), QStringLiteral("31500"));
    QCOMPARE(sample.value("BUSmV"), QStringLiteral("24000"));
    QCOMPARE(sample.value("CANOWN"), QStringLiteral("0"));
    QCOMPARE(bench.session.timeoutCount(), quint64(0));
}

void CanOpenEndToEndTests::speedRunsUnderKeepalive()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QVERIFY(bench.command("SPEED 100", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK SPEED RPM=100"));
    QCOMPARE(joint_can_state(&bench.board.can), JC_OPERATION_ENABLED);
    QCOMPARE(bench.board.lastValue(JC_ENABLE), JOINT_CAN_MODE_PV);
    // 100 rpm = 16667 mdeg/s at the output shaft = 100002 mrpm at the motor.
    QCOMPARE(bench.board.speedCommand, 100002);
    const auto keepalives = bench.board.keepalives;
    spin(800);
    QCOMPARE(joint_can_state(&bench.board.can), JC_OPERATION_ENABLED);
    QCOMPARE(bench.board.faults, 0U);
    QVERIFY(bench.board.keepalives >= keepalives + 12);
    QVERIFY(std::abs(fields(telemetry).value("SPDm").toLongLong() - 100002) <= 6);
    QCOMPARE(fields(telemetry).value("CANOWN"), QStringLiteral("0"));
    QCOMPARE(fields(telemetry).value("ST"), QStringLiteral("RUN"));
    for (const auto &command : bench.board.console) QVERIFY(!command.startsWith("SPEED"));

    const auto disables = bench.board.count(JC_DISABLE);
    bench.session.emergencyStop();
    QVERIFY(waitUntil([&] { return bench.board.count(JC_DISABLE) > disables; }, 100));
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 1000));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK STOP PWM OFF"));
    QCOMPARE(joint_can_state(&bench.board.can), JC_SWITCH_ON_DISABLED);
    QVERIFY(!bench.board.running);
    QVERIFY(bench.idle());
    const auto rpdo = bench.board.sent(0x307) + bench.board.sent(0x207);
    spin(200);
    QCOMPARE(bench.board.sent(0x307) + bench.board.sent(0x207), rpdo);
}

void CanOpenEndToEndTests::calibrationIsAwaited()
{
    Bench bench([](Board &board) {
        board.calibrated = false;
        board.calibrationMs = 1500;
    });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy log(&bench.session, &CanSession::logMessage);
    QVERIFY(bench.idle());
    QElapsedTimer elapsed;
    elapsed.start();
    QVERIFY(bench.session.requestCommand("SPEED -100"));
    QVERIFY(waitUntil([&] { return !finished.isEmpty(); }, 5000));
    QVERIFY(succeeded(finished));
    QVERIFY(elapsed.elapsed() >= 1400);
    QVERIFY(bench.board.sawCalibrating && bench.board.calibrated);
    QCOMPARE(bench.board.speedCommand, -100002);
    bool reported = false;
    for (const auto &entry : log) reported = reported || entry.first().toString().contains(QStringLiteral("校准中"));
    QVERIFY(reported);
    QVERIFY(bench.command("STOP", finished));
    QVERIFY(succeeded(finished));
}

void CanOpenEndToEndTests::positionHoldAndModeChanges()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QVERIFY(bench.command("POSITION 16384", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK POSITION COUNTS=16384"));
    QCOMPARE(bench.board.lastValue(JC_POSITION), 16384);
    // MOVE is relative to the position the host last received (TPDO1), like RS485 MOVE at rest.
    QVERIFY(waitUntil([&] { return !telemetry.isEmpty() && fields(telemetry).value("POS") == QStringLiteral("16384"); }, 1000));

    QVERIFY(bench.command("MOVE -8192", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK POSITION COUNTS=8192"));
    QCOMPARE(bench.board.lastValue(JC_POSITION), 8192);
    QVERIFY(waitUntil([&] { return fields(telemetry).value("POS") == QStringLiteral("8192"); }, 1000));

    const auto holds = bench.board.count(JC_HOLD);
    QVERIFY(bench.command("HOLD", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK POSITION COUNTS=8192"));
    QVERIFY(bench.board.count(JC_HOLD) > holds);
    QVERIFY(bench.board.can.halted);

    QVERIFY(bench.command("SPEED 0", finished));
    QCOMPARE(reply(finished), QByteArray("OK SPEED RPM=0"));
    QCOMPARE(bench.board.can.mode, qint8(JOINT_CAN_MODE_PV));
    QVERIFY(bench.board.speedLoop);
    QCOMPARE(bench.board.speedCommand, 0);

    QVERIFY(bench.command("POSITION 0", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(bench.board.can.mode, qint8(JOINT_CAN_MODE_PP));
    QVERIFY(!bench.board.can.halted);
    QVERIFY(waitUntil([&] { return bench.board.counts() == 0; }, 1000));
    QCOMPARE(joint_can_state(&bench.board.can), JC_OPERATION_ENABLED);
    QCOMPARE(bench.board.faults, 0U);
    for (const auto &command : bench.board.console)
        for (const char *verb : {"SPEED", "POSITION", "MOVE", "HOLD", "START"}) QVERIFY(!command.startsWith(verb));
    QVERIFY(bench.command("STOP", finished));
    QCOMPARE(joint_can_state(&bench.board.can), JC_SWITCH_ON_DISABLED);
}

void CanOpenEndToEndTests::modelIsConfirmedBySdo()
{
    Bench bench([](Board &board) { board.confirmed = false; });
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy parameters(&bench.session, &CanSession::parametersReceived);
    QVERIFY(bench.command("SPEED 100", finished));
    QVERIFY(!succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("ERR MOTOR SELECTION REQUIRED; USE MOTOR 1..4"));
    QCOMPARE(bench.board.count(JC_ENABLE), 0);
    QCOMPARE(joint_can_state(&bench.board.can), JC_SWITCH_ON_DISABLED);

    QVERIFY(bench.command("MOTOR 2", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK MOTOR TYPE=2"));
    QCOMPARE(bench.board.lastValue(JC_MOTOR), 2);
    QCOMPARE(fields(parameters).value("MCONF"), QStringLiteral("1"));
    QVERIFY(!bench.board.console.contains("MOTOR 2"));

    QVERIFY(bench.command("SPEED 100", finished));
    QVERIFY(succeeded(finished));
    QVERIFY(bench.command("MOTOR 2", finished));
    QVERIFY(!succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("ERR MOTOR REQUIRES STOPPED"));
    QCOMPARE(joint_can_state(&bench.board.can), JC_OPERATION_ENABLED);
    QVERIFY(bench.command("STOP", finished));
}

void CanOpenEndToEndTests::textCommandsUseDomainObject()
{
    Bench bench({}, 5000);
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy parameters(&bench.session, &CanSession::parametersReceived);
    QVERIFY(bench.command("PVEL 150", finished));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK PVEL"));
    QVERIFY(bench.board.console.contains("PVEL 150"));
    QCOMPARE(fields(parameters).value("PVEL"), QStringLiteral("150"));

    QVERIFY(bench.command("ZEROPOS", finished));
    QCOMPARE(reply(finished), QByteArray("OK ZEROPOS"));
    QCOMPARE(bench.board.counts(), qint64(0));

    QVERIFY(bench.command("CANID 5", finished));
    QVERIFY(!succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("ERR NOT SUPPORTED OVER CAN"));
    QVERIFY(bench.command("START 100", finished));
    QCOMPARE(reply(finished), QByteArray("ERR USE CIA402"));
    QVERIFY(!bench.board.console.contains("START 100"));
    QCOMPARE(bench.board.count(JC_ENABLE), 0);
    QCOMPARE(bench.session.timeoutCount(), quint64(0));
}

void CanOpenEndToEndTests::controlTimeoutFaultThenReset()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QSignalSpy telemetry(&bench.session, &CanSession::telemetryReceived);
    QSignalSpy parameters(&bench.session, &CanSession::parametersReceived);
    QVERIFY(bench.command("SPEED 100", finished));
    // RPDOs are lost: the firmware control timeout (0x2003, 300 ms) faults the drive.
    bench.board.dropToBoard = [](const CanFrame &frame) { return frame.id == 0x207 || frame.id == 0x307; };
    QVERIFY(waitUntil([&] { return joint_can_state(&bench.board.can) == JC_FAULT; }, 1000));
    QCOMPARE(bench.board.can.error_code, quint16(0x8130));
    QVERIFY(waitUntil([&] { return fields(telemetry).value("FLT") == QStringLiteral("1024"); }, 1000));
    bench.board.dropToBoard = {};
    spin(100);
    const auto rpdo = bench.board.sent(0x307) + bench.board.sent(0x207);
    spin(200);
    QCOMPARE(bench.board.sent(0x307) + bench.board.sent(0x207), rpdo);

    const auto from = bench.board.received.size();
    QVERIFY(bench.command("RESET", finished, 4000));
    QVERIFY(succeeded(finished));
    QCOMPARE(reply(finished), QByteArray("OK RESETTING"));
    QCOMPARE(bench.board.restarts, 1);
    QVERIFY(bench.board.find(0x607, CanOpen::sdo(0x2B, 0x6040, 0, 0x80), from) > from);
    QVERIFY(bench.board.find(0, QByteArray::fromHex("0107"), from) > from);
    QCOMPARE(bench.board.can.nmt, quint8(5));
    QCOMPARE(joint_can_state(&bench.board.can), JC_SWITCH_ON_DISABLED);
    QCOMPARE(fields(telemetry).value("FLT"), QStringLiteral("0"));
    QCOMPARE(fields(parameters).value("MCONF"), QStringLiteral("0"));
    QVERIFY(bench.session.isOpen());
}

void CanOpenEndToEndTests::stopFallsBackToNmtStop()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    bench.board.can.timeout_ms = 1000;
    QVERIFY(bench.command("SPEED 100", finished));
    // Control words are lost until the NMT Stop arrives.
    bool nmtStop = false;
    bench.board.dropToBoard = [&](const CanFrame &frame) {
        if (frame.id == 0 && frame.data == QByteArray::fromHex("0207")) nmtStop = true;
        return !nmtStop && (frame.id == 0x307 || frame.id == 0x607);
    };
    const auto from = bench.board.received.size();
    bench.session.emergencyStop();
    QVERIFY(waitUntil([&] { return finished.last().at(0).toString() == QStringLiteral("STOP"); }, 2000));
    QVERIFY(succeeded(finished));
    QVERIFY(nmtStop);
    const auto stop = bench.board.find(0, QByteArray::fromHex("0207"), from);
    QVERIFY(bench.board.find(0, QByteArray::fromHex("0107"), stop) > stop);
    QVERIFY(!bench.board.running);
    QCOMPARE(bench.board.faults, 0U);
    QCOMPARE(joint_can_state(&bench.board.can), JC_SWITCH_ON_DISABLED);
    QVERIFY(bench.idle());
    QCOMPARE(bench.board.can.nmt, quint8(5));
    QVERIFY(bench.session.isOpen());
}

void CanOpenEndToEndTests::otherPortStopReleasesControl()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.command("SPEED 100", finished));
    // STOP from RS485 or H1: firmware handle_command() stops the drive.
    joint_can_local_stop(&bench.board.can);
    bench.board.running = bench.board.enabled = false;
    spin(150);
    const auto rpdo = bench.board.sent(0x307) + bench.board.sent(0x207);
    spin(300);
    QCOMPARE(bench.board.sent(0x307) + bench.board.sent(0x207), rpdo);
    QCOMPARE(joint_can_state(&bench.board.can), JC_SWITCH_ON_DISABLED);
    QCOMPARE(bench.board.faults, 0U);
    QVERIFY(bench.session.isOpen());
    QVERIFY(bench.idle());
}

void CanOpenEndToEndTests::disconnectDisablesDrive()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.command("POSITION 1000", finished));
    QVERIFY(bench.board.running);
    bench.session.disconnectPort();
    QVERIFY(waitUntil([&] { return !bench.board.running; }, 200));
    QCOMPARE(joint_can_state(&bench.board.can), JC_SWITCH_ON_DISABLED);
    QCOMPARE(bench.board.faults, 0U);
}

void CanOpenEndToEndTests::lostSegmentAnswerIsRepeated()
{
    Bench bench;
    QSignalSpy finished(&bench.session, &CanSession::commandFinished);
    QVERIFY(bench.idle());
    int segments = 0;
    bool armed = true;
    bench.board.dropToHost = [&](const CanFrame &frame) {
        if (!armed || frame.id != 0x587 || (quint8(frame.data.at(0)) & 0xE0) != 0 || !bench.board.console.contains("PVEL 150"))
            return false;
        if (++segments < 2) return false;
        armed = false;
        return true;
    };
    QVERIFY(bench.command("PVEL 150", finished));
    QVERIFY(succeeded(finished));
    QVERIFY(!armed);
    QCOMPARE(bench.board.console.count("PVEL 150"), 1);
    QCOMPARE(bench.session.timeoutCount(), quint64(1));
}

void CanOpenEndToEndTests::silentNodeIsDetected()
{
    Bench bench([](Board &board) { board.can.heartbeat_ms = 100; });
    QSignalSpy errors(&bench.session, &CanSession::linkError);
    QVERIFY(bench.idle());
    bench.board.silent = true;
    QElapsedTimer elapsed;
    elapsed.start();
    QVERIFY(waitUntil([&] { return !bench.session.isOpen(); }, 1500));
    QVERIFY(elapsed.elapsed() < 600);
    QCOMPARE(errors.size(), 1);
}

QTEST_GUILESS_MAIN(CanOpenEndToEndTests)
#include "tst_canconsole.moc"
